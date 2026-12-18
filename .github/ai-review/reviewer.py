#!/usr/bin/env python3
"""AI PR reviewer for CycleIQ/bldc.

Runs Claude Code headless on a pull request and posts the result as a GitHub
App: a review with inline comments that approves or requests changes, replies
in its own threads, and opens a PR for a learning when asked. How it fits
together is in README.md next to this file.

Claude only reads: it gets Read, Grep and Glob in the PR checkout and the
context directory, no shell, no network tools, and no GitHub token. It returns
structured JSON, and this script decides what gets posted:

- a review approves only if nothing blocks (see blocks()), no earlier blocking
  thread is still open, and Claude said approve;
- a run that hits the turn or time cap, or fails, never approves and
  dismisses the reviewer's earlier approval.

Usage (from the workflow; see .github/workflows/ai-review.yml):
  reviewer.py run           act on $GITHUB_EVENT_PATH
  reviewer.py local BASE HEAD [--safety]
                            review a local diff and print what would be posted

Standard library only, Python 3.10+.
"""

from __future__ import annotations

import argparse
import base64
import dataclasses
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import urllib.error
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
API = os.environ.get("GITHUB_API_URL", "https://api.github.com")
GUIDE_PATH = ".github/ai-review/guide.md"
LEARNINGS_MARKER = "<!-- New learnings are appended below this line. -->"
APPS_MK = "applications/applications.mk"

FINDING_MARK = "ai-review:finding"
REVIEW_MARK = "ai-review:review"
NOTES_MARK = "ai-review:notes"
# GitHub rejects a review body over 65,536 characters.
MAX_NOTES_CHARS = 20000

SEVERITIES = ["blocking", "should-fix", "nit"]
CATEGORIES = ["bug", "safety", "quality", "perf"]
TRUSTED_FOR_LEARNING = {"OWNER", "MEMBER"}
# Nits are optional: a full review posts only the first few, a follow-up none.
MAX_NITS = 3
# Who the reviewer answers: people with write access, and bots (an App can
# only comment where it is installed, so a bot here is one Dawid added).
TRUSTED_TO_TALK = {"OWNER", "MEMBER", "COLLABORATOR"}


def may_talk(comment: dict) -> bool:
    return (comment.get("author_association") in TRUSTED_TO_TALK
            or comment["user"].get("type") == "Bot")
# Stop answering in a thread after this many of our own replies in it, so two
# bots can't talk forever.
MAX_REPLIES_PER_THREAD = 6


def env_int(name: str, default: int) -> int:
    try:
        return int(os.environ.get(name, default))
    except ValueError:
        return default


# Caps. A run that hits one says so and never approves.
REVIEW_MAX_TURNS = env_int("AI_REVIEW_MAX_TURNS", 80)
REVIEW_TIMEOUT_MIN = env_int("AI_REVIEW_TIMEOUT_MIN", 30)
SAFETY_MAX_TURNS = env_int("AI_REVIEW_SAFETY_MAX_TURNS", 150)
SAFETY_TIMEOUT_MIN = env_int("AI_REVIEW_SAFETY_TIMEOUT_MIN", 50)
REPLY_MAX_TURNS = env_int("AI_REVIEW_REPLY_MAX_TURNS", 30)
REPLY_TIMEOUT_MIN = env_int("AI_REVIEW_REPLY_TIMEOUT_MIN", 10)
MODEL = os.environ.get("AI_REVIEW_MODEL", "opus")

# --------------------------------------------------------------------------
# Output schemas

FINDING_SCHEMA = {
    "type": "object",
    "properties": {
        "path": {"type": "string"},
        "line": {"type": "integer", "minimum": 1},
        "start_line": {"type": "integer", "minimum": 1},
        "category": {"type": "string", "enum": CATEGORIES},
        "severity": {"type": "string", "enum": SEVERITIES},
        "confidence": {"type": "string", "enum": ["high", "uncertain"]},
        "title": {"type": "string"},
        "body": {"type": "string"},
    },
    "required": ["path", "line", "category", "severity", "confidence",
                 "title", "body"],
}

REVIEW_SCHEMA = {
    "type": "object",
    "properties": {
        "summary": {"type": "string"},
        "agent_notes": {"type": "string"},
        "findings": {"type": "array", "items": FINDING_SCHEMA},
        "resolved_threads": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "thread_id": {"type": "string"},
                    "reason": {"type": "string"},
                },
                "required": ["thread_id", "reason"],
            },
        },
        "verdict": {"type": "string", "enum": ["approve", "request_changes"]},
        "verdict_reason": {"type": "string"},
        "general_concern": {"type": "boolean"},
    },
    "required": ["summary", "agent_notes", "findings", "resolved_threads",
                 "verdict", "verdict_reason", "general_concern"],
}

LEARNING_SCHEMA = {
    "type": "object",
    "properties": {
        "remember": {"type": "boolean"},
        "title": {"type": "string"},
        "rule": {"type": "string"},
    },
    "required": ["remember", "title", "rule"],
}


def reply_schema(allow_learning: bool) -> dict:
    props = {"reply": {"type": "string"}, "resolve": {"type": "boolean"}}
    required = ["reply", "resolve"]
    if allow_learning:
        props["learning"] = LEARNING_SCHEMA
        required.append("learning")
    return {"type": "object", "properties": props, "required": required}


SAFETY_MODE = """## Mode: safety review

This PR is labelled `safety`: it changes how the motor behaves for the rider.
Follow the guide's "Safety mode" section in full. `should-fix` findings block
too, so use that severity only for what the guide lists under it, never for
comments or wording. Take the time to trace every path to the motor
command; approve only if you would ride on it."""

NORMAL_MODE = """## Mode: normal review

If the change alters how the motor behaves for the rider (limits, assist,
walk, timeouts, faults) and the PR isn't labelled `safety`, raise a
`blocking` `safety` finding saying it needs the label and a safety review."""

FULL_REVIEW = """## Scope: full review

This is the first review of this PR (or a full re-review someone asked for).
Review the whole diff. Earlier threads in `threads.json`, resolved or not,
still count: don't raise a resolved one again."""

FOLLOW_UP = """## Scope: follow-up review

You reviewed this PR before, at {prev}. `since.patch` holds only what changed
since then (`git diff {prev}..head` on the PR's files). This round:

- Check each open thread in `threads.json` against the current code.
- Review the changes in `since.patch`, using the full diff and the code for
  context.
- Raise a finding on code that `since.patch` doesn't change only if it is
  `blocking` and earlier rounds missed it. Everything else there was already
  reviewed: leave it.
- If the new commits make unchanged code wrong (a changed contract, a new
  caller from a faster context), anchor the finding on the changed line in
  `since.patch` that causes it, and name the affected code in the body.
- Don't raise nits. The script drops them, and drops `should-fix` findings
  outside `since.patch`.

`previous_notes.md` holds your notes from the earlier reviews (what you
traced, the walkthrough). Build on them instead of tracing the unchanged
code again.

The `summary` covers only this round: what the new commits change and
whether they fix the open threads. Don't describe the PR again; the first
review did. `agent_notes` likewise covers only what this round traced or
changed.

If the new commits fix what was asked and break nothing, approve."""

LEARNING_ON = """## Learning

The person asked you to remember something. If it is a rule that would
apply to future pull requests, fill `learning`: `remember` true, a short
`title`, and a `rule` written as general guidance (one to three sentences,
no PR numbers, file names or one-off details unless the rule is about that
file). If what they asked is specific to this one fix, or wrong, set
`remember` false and explain in your reply. The rule goes into the review
guide through a pull request Dawid reviews; say so in your reply."""

LEARNING_OFF = """## Learning

You only learn when Dawid explicitly asks you to remember something. This
reply doesn't ask that, so don't offer to."""

# --------------------------------------------------------------------------
# Pure helpers (unit-tested in test_reviewer.py)


def norm_login(login: str) -> str:
    """'name[bot]' and 'name' are the same account in REST and GraphQL."""
    return login.removesuffix("[bot]")


def parse_fork_paths(script_text: str) -> list[str]:
    """FORK_PATHS=( ... ) from scripts/update-upstream.sh."""
    m = re.search(r"FORK_PATHS=\((.*?)\)", script_text, re.DOTALL)
    if not m:
        return []
    return [p for p in m.group(1).split() if not p.startswith("#")]


def upstream_files(changed: list[str], fork_paths: list[str]) -> list[str]:
    """Changed paths that belong to upstream VESC (outside the fork paths)."""
    out = []
    for path in changed:
        if any(path == p or path.startswith(p.rstrip("/") + "/")
               for p in fork_paths):
            continue
        out.append(path)
    return out


def commentable_lines(diff_text: str,
                      added_only: bool = False) -> dict[str, dict[int, int]]:
    """For each file, new-side line -> hunk index, for lines GitHub accepts
    inline comments on (added and context lines inside a hunk), or with
    added_only, for added lines only."""
    result: dict[str, dict[int, int]] = {}
    path = None
    line = 0
    hunk = -1
    in_hunk = False
    for raw in diff_text.splitlines():
        if raw.startswith("diff --git "):
            path, in_hunk = None, False
            continue
        if raw.startswith("+++ "):
            target = raw[4:].strip()
            path = None if target == "/dev/null" else target.removeprefix("b/")
            if path is not None:
                result.setdefault(path, {})
            in_hunk = False
            continue
        if raw.startswith("--- ") and not in_hunk:
            continue
        m = re.match(r"@@ -\d+(?:,\d+)? \+(\d+)(?:,\d+)? @@", raw)
        if m:
            line = int(m.group(1))
            hunk += 1
            in_hunk = True
            continue
        if not in_hunk or path is None:
            continue
        if raw.startswith(("+", " ")):
            if raw.startswith("+") or not added_only:
                result[path][line] = hunk
            line += 1
        elif raw.startswith(("-", "\\")):
            continue
        else:
            in_hunk = False
    return result


def blocks(finding: dict, safety: bool) -> bool:
    sev = finding.get("severity")
    return sev == "blocking" or (safety and sev == "should-fix")


def last_reviewed_head(reviews: list[dict], safety: bool) -> str | None:
    """Head of the reviewer's last completed review in the same mode, so a
    PR labelled `safety` gets a full safety review before any follow-up."""
    for r in reversed(reviews):
        meta = read_marker(REVIEW_MARK, r.get("body"))
        if (meta and meta.get("head") and not meta.get("capped")
                and bool(meta.get("safety")) == safety):
            # Reasons to block that aren't in threads would be forgotten.
            if (meta.get("general_concern") or meta.get("outside_blocking")
                    or meta.get("bare_request")):
                return None
            return meta["head"]
    return None


def scope_findings(findings: list[dict],
                   since_lines: dict[str, dict[int, int]] | None):
    """Applies the scope rules; returns (kept, dropped).

    A full review (since_lines None) keeps everything but the nits past
    MAX_NITS. A follow-up keeps blocking findings anywhere, should-fix
    findings only on code changed since the last review, and no nits."""
    kept, dropped, nits = [], [], 0
    for f in findings:
        sev = f.get("severity")
        if since_lines is None:
            ok = sev != "nit" or nits < MAX_NITS
            nits += sev == "nit"
        elif sev == "blocking":
            ok = True
        elif sev == "should-fix":
            ok = f.get("line") in since_lines.get(f.get("path", ""), {})
        else:
            ok = False
        (kept if ok else dropped).append(f)
    return kept, dropped


def place_findings(findings: list[dict], lines: dict[str, dict[int, int]]):
    """Splits findings into (inline, outside_diff)."""
    inline, outside = [], []
    for f in findings:
        hunks = lines.get(f.get("path", ""), {})
        line = f.get("line")
        start = f.get("start_line")
        ok = line in hunks
        if ok and start is not None:
            ok = start < line and hunks.get(start) == hunks[line]
            if not ok:
                f = {k: v for k, v in f.items() if k != "start_line"}
                ok = True
        (inline if ok else outside).append(f)
    return inline, outside


def marker(kind: str, data: dict) -> str:
    return f"<!-- {kind} {json.dumps(data, sort_keys=True)} -->"


def read_marker(kind: str, body: str | None) -> dict | None:
    if not body:
        return None
    m = re.search(r"<!-- " + re.escape(kind) + r" (\{.*?\}) -->", body)
    if not m:
        return None
    try:
        return json.loads(m.group(1))
    except json.JSONDecodeError:
        return None


def finding_text(f: dict) -> str:
    tag = f"{f['category']} · {f['severity']}"
    if f.get("confidence") == "uncertain":
        tag += " · uncertain"
    return f"**[{tag}]** {f['title'].strip()}\n\n{f['body'].strip()}"


def finding_body(f: dict, safety: bool) -> str:
    data = {"blocks": blocks(f, safety), "severity": f["severity"],
            "category": f["category"]}
    return finding_text(f) + "\n\n" + marker(FINDING_MARK, data)


def decide(new_findings: list[dict], open_prior_blocking: int, verdict: str,
           general_concern: bool, safety: bool) -> str:
    """The review event. Claude's verdict can only make it stricter."""
    if (verdict != "approve" or general_concern or open_prior_blocking
            or any(blocks(f, safety) for f in new_findings)):
        return "REQUEST_CHANGES"
    return "APPROVE"


def notes_block(notes: str) -> str:
    """Agent notes as an HTML comment: hidden on GitHub, present in the raw
    body that agents read through the API."""
    notes = (notes or "").strip()
    if not notes:
        return ""
    if len(notes) > MAX_NOTES_CHARS:
        notes = notes[:MAX_NOTES_CHARS] + "\n[notes truncated]"
    # No "--" at all, so nothing in the notes can end the comment.
    notes = notes.replace("--", "-&#45;")
    return f"<!-- {NOTES_MARK}\n{notes}\n-->"


def read_notes(body: str | None) -> str:
    m = re.search(r"<!-- " + re.escape(NOTES_MARK) + r"\n(.*?)\n-->",
                  body or "", re.S)
    return m.group(1) if m else ""


def earlier_notes(reviews: list[dict], keep=lambda head: True) -> str:
    """The agent notes of earlier reviews whose head `keep` accepts (still in
    the branch's history), oldest first."""
    parts = []
    for r in reviews:
        notes = read_notes(r.get("body"))
        meta = read_marker(REVIEW_MARK, r.get("body")) or {}
        if notes and keep(meta.get("head", "")):
            parts.append(f"## Review of {str(meta.get('head', '?'))[:12]}"
                         f"\n\n{notes}")
    return "\n\n".join(parts)


def review_body(out: dict, outside: list[dict], event: str, safety: bool,
                head_sha: str, counts: dict, noted: list[dict] = (),
                overridden: bool = False, slug: str = "diffinitely") -> str:
    parts = []
    title = "AI review (safety mode)" if safety else "AI review"
    verdict = "Approved" if event == "APPROVE" else "Changes requested"
    parts.append(f"## {title}: {verdict}\n")
    parts.append(out["summary"].strip() + "\n")
    tally = ", ".join(f"{n} {k}" for k, n in counts.items() if n)
    if tally:
        parts.append(f"**Findings:** {tally}.\n")
    if outside:
        parts.append("### Findings outside the diff\n")
        for f in outside:
            loc = f"`{f.get('path')}:{f.get('line')}`"
            text = finding_text(f).replace("\n", "\n  ")
            parts.append(f"- {loc} {text}")
        parts.append("")
    if noted:
        parts.append("### Not blocking (code outside the new commits)\n")
        for f in noted:
            loc = f"`{f.get('path')}:{f.get('line')}`"
            text = finding_text(f).replace("\n", "\n  ")
            parts.append(f"- {loc} {text}")
        parts.append("")
    reason = ("Changes were asked only for code outside the new commits, "
              "listed above as not blocking." if overridden
              else out["verdict_reason"].strip())
    parts.append(f"_{reason}_\n")
    parts.append("<sub>Reply in a thread to discuss a finding; I re-check and "
                 f"resolve it if you're right. Comment `@{slug} review` to "
                 "re-run the review.</sub>")
    notes = notes_block(out.get("agent_notes", ""))
    if notes:
        parts.append(notes)
    parts.append(marker(REVIEW_MARK, {
        "head": head_sha,
        "general_concern": bool(out.get("general_concern")),
        "outside_blocking": sum(blocks(f, safety) for f in outside),
        "capped": False, "safety": safety,
        "bare_request": out["verdict"] != "approve"
        and not any(blocks(f, safety) for f in out["findings"])}))
    return "\n".join(parts)


SECRET_PATTERNS = [
    re.compile(r"sk-ant-[A-Za-z0-9_\-]{10,}"),
    re.compile(r"gh[pousr]_[A-Za-z0-9]{20,}"),
    re.compile(r"github_pat_[A-Za-z0-9_]{20,}"),
    re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY-----"),
]


def redact(text: str, secrets: list[str]) -> str:
    """Never post a credential, whatever the model wrote."""
    for s in secrets:
        if s and len(s) >= 8:
            text = text.replace(s, "[redacted]")
    for pat in SECRET_PATTERNS:
        text = pat.sub("[redacted]", text)
    return text


def wants_review(body: str, slug: str) -> bool:
    return bool(re.search(r"@" + re.escape(slug) + r"\b.*\breview\b", body,
                          re.IGNORECASE | re.DOTALL))


def wants_learning(body: str) -> bool:
    return bool(re.search(r"\bremember\b", body, re.IGNORECASE))


@dataclasses.dataclass
class Plan:
    mode: str  # review | reply | skip
    reason: str = ""
    pr: int = 0
    comment_id: int = 0  # the comment we answer
    root_id: int = 0  # inline thread root, for review comment replies
    learn: bool = False
    full: bool = True  # review the whole diff, not only the new commits


def plan(event_name: str, event: dict, bot_login: str) -> Plan:
    """Decides what to do from the event alone. No API calls."""
    slug = norm_login(bot_login)
    if event_name in ("pull_request", "pull_request_target"):
        pr = event["pull_request"]
        n = pr["number"]
        action = event.get("action")
        if pr.get("draft"):
            return Plan("skip", "draft", n)
        if pr["head"]["repo"]["full_name"] != pr["base"]["repo"]["full_name"]:
            return Plan("skip", "fork PR (no secrets)", n)
        if norm_login(pr["user"]["login"]) == slug:
            return Plan("skip", "own PR", n)
        if action == "labeled":
            if event.get("label", {}).get("name") != "safety":
                return Plan("skip", "label is not safety", n)
            return Plan("review", "safety label added", n)
        if action in ("opened", "reopened", "synchronize",
                      "ready_for_review"):
            return Plan("review", action, n, full=action != "synchronize")
        return Plan("skip", f"action {action}", n)

    if event_name == "pull_request_review_comment":
        c = event["comment"]
        pr = event["pull_request"]
        n = pr["number"]
        if event.get("action") != "created":
            return Plan("skip", "not a new comment", n)
        if norm_login(c["user"]["login"]) == slug:
            return Plan("skip", "own comment", n)
        if not c.get("in_reply_to_id"):
            return Plan("skip", "not a reply", n)
        if not may_talk(c):
            return Plan("skip", "commenter has no write access", n)
        if pr.get("draft"):
            return Plan("skip", "draft", n)
        learn = (wants_learning(c["body"])
                 and c.get("author_association") in TRUSTED_FOR_LEARNING
                 and c["user"].get("type") == "User")
        return Plan("reply", "thread reply", n, c["id"], c["in_reply_to_id"],
                    learn)

    if event_name == "issue_comment":
        c = event["comment"]
        issue = event["issue"]
        n = issue["number"]
        if event.get("action") != "created" or "pull_request" not in issue:
            return Plan("skip", "not a new PR comment", n)
        if norm_login(c["user"]["login"]) == slug:
            return Plan("skip", "own comment", n)
        mention = r"@" + re.escape(slug) + r"\b"
        if not re.search(mention, c["body"], re.IGNORECASE):
            return Plan("skip", "not addressed to the reviewer", n)
        if not may_talk(c):
            return Plan("skip", "commenter has no write access", n)
        trusted = (c.get("author_association") in TRUSTED_FOR_LEARNING
                   and c["user"].get("type") == "User")
        if wants_learning(c["body"]):
            return Plan("reply", "learning request", n, c["id"], 0, trusted)
        if wants_review(c["body"], slug):
            return Plan("review", "review requested", n)
        return Plan("reply", "PR comment", n, c["id"], 0, False)

    return Plan("skip", f"event {event_name}")


def add_learning(guide: str, title: str, rule: str, source: str) -> str:
    title = " ".join(title.split()).rstrip(".")
    rule = " ".join(rule.split())
    entry = f"- **{title}.** {rule} ([source]({source}))"
    if LEARNINGS_MARKER not in guide:
        guide = guide.rstrip("\n") + "\n\n## Learnings\n\n" + LEARNINGS_MARKER
    return guide.rstrip("\n") + "\n" + entry + "\n"


# --------------------------------------------------------------------------
# Claude


@dataclasses.dataclass
class Outcome:
    ok: bool
    data: dict | None = None
    capped: bool = False
    reason: str = ""
    turns: int = 0


def claude_env(inherit: bool) -> dict:
    if inherit:
        return dict(os.environ)
    keep = ("PATH", "HOME", "LANG", "TMPDIR", "CLAUDE_CODE_OAUTH_TOKEN")
    env = {k: os.environ[k] for k in keep if k in os.environ}
    env["DISABLE_AUTOUPDATER"] = "1"
    env["CLAUDE_CODE_DISABLE_NONESSENTIAL_TRAFFIC"] = "1"
    return env


def run_claude(prompt: str, schema: dict, cwd: Path, ctx: Path,
               max_turns: int, timeout_min: float, effort: str,
               inherit_env: bool = False) -> Outcome:
    cmd = [os.environ.get("CLAUDE_BIN", "claude"), "-p",
           "--output-format", "json",
           "--json-schema", json.dumps(schema),
           "--model", MODEL, "--effort", effort,
           "--max-turns", str(max_turns),
           # Read-only tools, no settings or MCP servers from the checkout.
           "--restricted", "--tools", "Read,Grep,Glob",
           "--strict-mcp-config", "--disable-slash-commands",
           "--permission-prompts", "none", "--no-session-persistence",
           "--add-dir", str(ctx)]
    try:
        proc = subprocess.run(cmd, input=prompt, cwd=cwd, text=True,
                              capture_output=True, check=False,
                              timeout=timeout_min * 60,
                              env=claude_env(inherit_env))
    except subprocess.TimeoutExpired:
        return Outcome(False, capped=True,
                       reason=f"the {timeout_min:g}-minute time cap")
    sys.stderr.write(proc.stderr[-4000:])
    try:
        res = json.loads(proc.stdout)
    except json.JSONDecodeError:
        return Outcome(False, reason=f"claude exited {proc.returncode} "
                       f"without a result: {proc.stdout[-500:]!r}")
    turns = res.get("num_turns", 0)
    subtype = res.get("subtype", "")
    print(f"claude: subtype={subtype} turns={turns} "
          f"is_error={res.get('is_error')} "
          f"cost_usd~{res.get('total_cost_usd')}", file=sys.stderr)
    if subtype == "error_max_turns":
        return Outcome(False, capped=True, turns=turns,
                       reason=f"the {max_turns}-turn cap")
    if res.get("is_error") or "structured_output" not in res:
        return Outcome(False, turns=turns,
                       reason=f"an error ({subtype}): "
                       f"{str(res.get('result'))[:300]}")
    return Outcome(True, res["structured_output"], turns=turns)


def fill(template: str, **values: str) -> str:
    for k, v in values.items():
        template = template.replace("{{" + k + "}}", v)
    return template


# --------------------------------------------------------------------------
# GitHub


class GitHub:
    def __init__(self, token: str, repo: str, dry_run: bool = False):
        self.token = token
        self.repo = repo
        self.owner, self.name = repo.split("/")
        self.dry_run = dry_run

    def call(self, method: str, path: str, body: dict | None = None,
             accept: str = "application/vnd.github+json"):
        if self.dry_run and method != "GET":
            print(f"DRY RUN {method} {path}\n{json.dumps(body, indent=2)}")
            return {}
        url = path if path.startswith("http") else f"{API}{path}"
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(url, data=data, method=method)
        req.add_header("Authorization", f"Bearer {self.token}")
        req.add_header("Accept", accept)
        req.add_header("X-GitHub-Api-Version", "2022-11-28")
        if data is not None:
            req.add_header("Content-Type", "application/json")
        try:
            with urllib.request.urlopen(req, timeout=60) as r:
                raw = r.read()
        except urllib.error.HTTPError as e:
            detail = e.read().decode(errors="replace")[:1000]
            raise RuntimeError(f"{method} {path}: {e.code} {detail}") from e
        if accept.endswith("json"):
            return json.loads(raw) if raw else {}
        return raw.decode()

    def r(self, method: str, path: str, body: dict | None = None):
        return self.call(method, f"/repos/{self.repo}{path}", body)

    def paged(self, path: str) -> list:
        out, page = [], 1
        while True:
            sep = "&" if "?" in path else "?"
            got = self.r("GET", f"{path}{sep}per_page=100&page={page}")
            out += got
            if len(got) < 100:
                return out
            page += 1

    def graphql(self, query: str, **variables):
        if self.dry_run and query.lstrip().startswith("mutation"):
            print(f"DRY RUN graphql {query.split('(')[0]} {variables}")
            return {}
        res = self.call("POST", "/graphql",
                        {"query": query, "variables": variables})
        if res.get("errors"):
            raise RuntimeError(f"graphql: {res['errors']}")
        return res["data"]


THREADS_QUERY = """
query($owner: String!, $name: String!, $number: Int!, $cursor: String) {
  repository(owner: $owner, name: $name) {
    pullRequest(number: $number) {
      reviewThreads(first: 100, after: $cursor) {
        pageInfo { hasNextPage endCursor }
        nodes {
          id isResolved isOutdated path line resolvedBy { login }
          comments(first: 100) {
            nodes { databaseId author { login } body createdAt }
          }
        }
      }
    }
  }
}"""

RESOLVE_MUTATION = """
mutation($id: ID!) {
  resolveReviewThread(input: {threadId: $id}) { thread { isResolved } }
}"""

UNRESOLVE_MUTATION = """
mutation($id: ID!) {
  unresolveReviewThread(input: {threadId: $id}) { thread { isResolved } }
}"""


def resolve_thread(gh: "GitHub", t: dict):
    # Re-resolving keeps the first resolver, so take a hand-resolved thread
    # back first; otherwise it would never count as settled.
    if t.get("resolved_by_other"):
        gh.graphql(UNRESOLVE_MUTATION, id=t["id"])
    gh.graphql(RESOLVE_MUTATION, id=t["id"])


def bot_threads(gh: GitHub, pr: int, bot_login: str) -> list[dict]:
    """Review threads started by the reviewer."""
    threads, cursor = [], None
    while True:
        data = gh.graphql(THREADS_QUERY, owner=gh.owner, name=gh.name,
                          number=pr, cursor=cursor)
        rt = data["repository"]["pullRequest"]["reviewThreads"]
        threads += rt["nodes"]
        if not rt["pageInfo"]["hasNextPage"]:
            break
        cursor = rt["pageInfo"]["endCursor"]
    slug = norm_login(bot_login)
    out = []
    for t in threads:
        comments = t["comments"]["nodes"]
        if not comments or not comments[0]["author"]:
            continue
        if norm_login(comments[0]["author"]["login"]) != slug:
            continue
        t["blocks"] = bool((read_marker(FINDING_MARK, comments[0]["body"])
                            or {}).get("blocks"))
        # Settled only if the reviewer resolved it, not someone else by hand.
        by = norm_login((t.get("resolvedBy") or {}).get("login", ""))
        t["resolved_by_other"] = bool(t["isResolved"]) and by != slug
        t["isResolved"] = bool(t["isResolved"]) and by == slug
        out.append(t)
    return out


def bot_reviews(gh: GitHub, pr: int, bot_login: str) -> list[dict]:
    slug = norm_login(bot_login)
    return [r for r in gh.paged(f"/pulls/{pr}/reviews")
            if r.get("user") and norm_login(r["user"]["login"]) == slug]


def dismiss_approvals(gh: GitHub, pr: int, bot_login: str, why: str):
    for r in bot_reviews(gh, pr, bot_login):
        if r["state"] == "APPROVED":
            try:
                gh.r("PUT", f"/pulls/{pr}/reviews/{r['id']}/dismissals",
                     {"message": why, "event": "DISMISS"})
            except RuntimeError as e:
                print(f"warning: could not dismiss review {r['id']}: {e}",
                      file=sys.stderr)


def request_human_review(gh: GitHub, pr: dict):
    """Once the reviewer approves, ask the people in
    AI_REVIEW_REQUEST_REVIEWERS (comma-separated logins) to review."""
    wanted = [u.strip() for u in
              os.environ.get("AI_REVIEW_REQUEST_REVIEWERS", "").split(",")
              if u.strip() and u.strip() != pr["user"]["login"]]
    if not wanted:
        return
    try:
        gh.r("POST", f"/pulls/{pr['number']}/requested_reviewers",
             {"reviewers": wanted})
    except RuntimeError as e:
        print(f"warning: could not request review: {e}", file=sys.stderr)


# --------------------------------------------------------------------------
# Context


def git(repo: Path, *args: str) -> str:
    return subprocess.run(["git", "-C", str(repo), *args], check=True,
                          capture_output=True, text=True).stdout


def build_context(ctx: Path, repo: Path, trusted: Path, base: str, head: str,
                  pr_info: dict, threads: list[dict],
                  since: str | None = None) -> tuple[str, str | None]:
    """Writes the context files; returns the diff and, with `since`, the
    diff of the PR's files from `since` to head."""
    ctx.mkdir(parents=True, exist_ok=True)
    diff = git(repo, "diff", "--no-color", "-M", f"{base}...{head}")
    status = git(repo, "diff", "--name-status", "-M", f"{base}...{head}")
    changed = git(repo, "diff", "--name-only", "-M",
                  f"{base}...{head}").split()
    script = trusted / "scripts/update-upstream.sh"
    fork_paths = parse_fork_paths(script.read_text()) if script.exists() \
        else []
    up = upstream_files(changed, fork_paths)
    up_text = "\n".join(
        f"{p}  (only the line 'include applications/cycleIQ/cycleIQ.mk' "
        f"may differ from upstream)" if p == APPS_MK else p for p in up)
    (ctx / "diff.patch").write_text(diff)
    (ctx / "files.txt").write_text(status)
    (ctx / "upstream.txt").write_text(up_text or "(none)\n")
    (ctx / "pr.json").write_text(json.dumps(pr_info, indent=2))
    (ctx / "threads.json").write_text(json.dumps([
        {"thread_id": t["id"], "resolved": t["isResolved"],
         "path": t["path"], "line": t["line"],
         "outdated": t.get("isOutdated"),
         "comments": [{"author": (c["author"] or {}).get("login"),
                       "body": c["body"]} for c in t["comments"]["nodes"]]}
        for t in threads], indent=2))
    since_diff = None
    if since:
        since_diff = git(repo, "diff", "--no-color", "-M", f"{since}..{head}",
                         "--", *changed) if changed else ""
        (ctx / "since.patch").write_text(since_diff or "(no changes)\n")
    return diff, since_diff


def pr_info(pr: dict, safety: bool) -> dict:
    return {"number": pr["number"], "title": pr["title"],
            "body": pr.get("body") or "", "author": pr["user"]["login"],
            "labels": [lb["name"] for lb in pr.get("labels", [])],
            "safety_mode": safety, "base_sha": pr["base"]["sha"],
            "head_sha": pr["head"]["sha"]}


def review_prompt(trusted: Path, ctx: Path, safety: bool,
                  since: str | None = None) -> str:
    scope = FOLLOW_UP.replace("{prev}", since[:12]) if since else FULL_REVIEW
    return fill((HERE / "prompts/review.md").read_text(),
                CONTEXT_DIR=str(ctx), MODE=SAFETY_MODE if safety
                else NORMAL_MODE, SCOPE=scope,
                GUIDE=(trusted / GUIDE_PATH).read_text())


def is_ancestor(repo: Path, old: str, new: str) -> bool:
    return subprocess.run(["git", "-C", str(repo), "merge-base",
                           "--is-ancestor", old, new],
                          capture_output=True).returncode == 0


# --------------------------------------------------------------------------
# Modes


def do_review(gh: GitHub, pr_n: int, bot_login: str, repo: Path,
              trusted: Path, ctx: Path, secrets: list[str],
              full: bool = True):
    pr = gh.r("GET", f"/pulls/{pr_n}")
    if pr.get("draft") or pr["state"] != "open":
        print("skip: draft or closed")
        return
    if pr["head"]["repo"]["full_name"] != pr["base"]["repo"]["full_name"]:
        print("skip: fork PR")
        return
    if norm_login(pr["user"]["login"]) == norm_login(bot_login):
        print("skip: own PR")
        return
    safety = any(lb["name"] == "safety" for lb in pr["labels"])
    head = pr["head"]["sha"]
    threads = bot_threads(gh, pr_n, bot_login)
    since = None
    reviews = bot_reviews(gh, pr_n, bot_login)
    if not full:
        prev = last_reviewed_head(reviews, safety)
        # A force-push that dropped the reviewed commit gets a full review.
        if prev and prev != head and is_ancestor(repo, prev, head):
            since = prev
    diff, since_diff = build_context(ctx, repo, trusted, pr["base"]["sha"],
                                     head, pr_info(pr, safety), threads,
                                     since)
    if since:
        (ctx / "previous_notes.md").write_text(
            earlier_notes(reviews, lambda h: bool(h)
                          and is_ancestor(repo, h, head)) or "(none)\n")
    print(f"scope: {'follow-up since ' + since if since else 'full'}")
    out = run_claude(review_prompt(trusted, ctx, safety, since),
                     REVIEW_SCHEMA,
                     repo, ctx,
                     SAFETY_MAX_TURNS if safety else REVIEW_MAX_TURNS,
                     SAFETY_TIMEOUT_MIN if safety else REVIEW_TIMEOUT_MIN,
                     "max" if safety else "high")
    if not out.ok:
        post_incomplete(gh, pr_n, head, bot_login, out)
        return
    post_review(gh, pr, out.data, diff, threads, safety, bot_login, secrets,
                None if since_diff is None
                else commentable_lines(since_diff, added_only=True))


def post_incomplete(gh: GitHub, pr_n: int, head: str, bot_login: str,
                    out: Outcome):
    what = "stopped at " + out.reason if out.capped else \
        "failed with " + out.reason
    body = (f"## AI review: not completed\n\nThe review {what}, so I'm not "
            f"approving this commit. Comment `@{norm_login(bot_login)} "
            f"review` to try again.\n\n"
            + marker(REVIEW_MARK, {"head": head, "capped": True,
                                   "general_concern": True}))
    dismiss_approvals(gh, pr_n, bot_login,
                      "Superseded: the review of the latest commit did not "
                      "complete.")
    gh.r("POST", f"/pulls/{pr_n}/reviews",
         {"commit_id": head, "body": body, "event": "COMMENT"})


def post_review(gh: GitHub, pr: dict, data: dict, diff: str,
                threads: list[dict], safety: bool, bot_login: str,
                secrets: list[str],
                since_lines: dict[str, dict[int, int]] | None = None):
    pr_n, head = pr["number"], pr["head"]["sha"]
    open_threads = {t["id"]: t for t in threads if not t["isResolved"]}
    resolved = {r["thread_id"]: r["reason"]
                for r in data.get("resolved_threads", [])
                if r.get("thread_id") in open_threads}
    for tid, why in resolved.items():
        root = open_threads[tid]["comments"]["nodes"][0]["databaseId"]
        try:
            gh.r("POST", f"/pulls/{pr_n}/comments/{root}/replies",
                 {"body": redact(f"Resolved: {why}", secrets)})
            resolve_thread(gh, open_threads[tid])
        except RuntimeError as e:
            print(f"warning: could not resolve {tid}: {e}", file=sys.stderr)
            resolved.pop(tid, None)
    still_blocking = sum(1 for tid, t in open_threads.items()
                         if t["blocks"] and tid not in resolved)

    findings, dropped = scope_findings(data["findings"], since_lines)
    noted = [f for f in dropped if f["severity"] != "nit"]
    verdict = data["verdict"]
    if dropped:
        print(f"dropped {len(dropped)} findings out of scope: "
              + "; ".join(f"{f['severity']} {f['title']}" for f in dropped))
        # A request for changes that rested only on dropped findings has
        # nothing left to fix.
        if (verdict != "approve" and not data["general_concern"]
                and any(blocks(f, safety) for f in dropped)
                and not any(blocks(f, safety) for f in findings)):
            verdict = "approve"
    inline, outside = place_findings(findings, commentable_lines(diff))
    event = decide(findings, still_blocking, verdict,
                   data["general_concern"], safety)
    counts = {s: sum(f["severity"] == s for f in findings)
              for s in SEVERITIES}
    if still_blocking:
        counts["earlier blocking threads still open"] = still_blocking
    overridden = verdict != data["verdict"] and event == "APPROVE"
    slug = norm_login(bot_login)
    body = redact(review_body(data, outside, event, safety, head, counts,
                              noted, overridden, slug), secrets)
    comments = []
    for f in inline:
        c = {"path": f["path"], "line": f["line"], "side": "RIGHT",
             "body": redact(finding_body(f, safety), secrets)}
        if f.get("start_line"):
            c.update(start_line=f["start_line"], start_side="RIGHT")
        comments.append(c)
    payload = {"commit_id": head, "body": body, "event": event,
               "comments": comments}
    try:
        gh.r("POST", f"/pulls/{pr_n}/reviews", payload)
    except RuntimeError as e:
        # A line GitHub won't take: post everything in the body instead.
        print(f"warning: review with inline comments failed: {e}",
              file=sys.stderr)
        # Without the notes, so a body too long for GitHub can't fail twice.
        body = redact(review_body({**data, "agent_notes": ""}, findings,
                                  event, safety, head, counts, noted,
                                  overridden, slug), secrets)
        gh.r("POST", f"/pulls/{pr_n}/reviews",
             {"commit_id": head, "body": body, "event": event})
    print(f"posted {event} with {len(comments)} inline comments")
    if event == "APPROVE":
        request_human_review(gh, pr)


def maybe_approve(gh: GitHub, pr: dict, bot_login: str):
    """After a thread is resolved in discussion: approve if the reviewer's
    last verdict on the current head was 'changes requested' only because of
    threads that are now all resolved."""
    reviews = [r for r in bot_reviews(gh, pr["number"], bot_login)
               if r["state"] in ("APPROVED", "CHANGES_REQUESTED",
                                 "COMMENTED", "DISMISSED")
               and read_marker(REVIEW_MARK, r.get("body"))]
    if not reviews:
        return
    last = reviews[-1]
    meta = read_marker(REVIEW_MARK, last["body"])
    if (last["state"] != "CHANGES_REQUESTED"
            or last.get("commit_id") != pr["head"]["sha"]
            or meta.get("head") != pr["head"]["sha"]
            or meta.get("capped") or meta.get("general_concern")
            or meta.get("outside_blocking") or meta.get("bare_request")):
        return
    open_blocking = [t for t in bot_threads(gh, pr["number"], bot_login)
                     if t["blocks"] and not t["isResolved"]]
    if open_blocking:
        return
    body = ("## AI review: Approved\n\nAll blocking findings on this commit "
            "were resolved in discussion.\n\n"
            + marker(REVIEW_MARK, {"head": pr["head"]["sha"],
                                   "safety": meta.get("safety", False),
                                   "general_concern": False,
                                   "outside_blocking": 0, "capped": False}))
    gh.r("POST", f"/pulls/{pr['number']}/reviews",
         {"commit_id": pr["head"]["sha"], "body": body, "event": "APPROVE"})
    print("approved after discussion")
    request_human_review(gh, pr)


def do_reply(gh: GitHub, p: Plan, bot_login: str, repo: Path, trusted: Path,
             ctx: Path, secrets: list[str]):
    pr = gh.r("GET", f"/pulls/{p.pr}")
    if pr["head"]["repo"]["full_name"] != pr["base"]["repo"]["full_name"]:
        print("skip: fork PR")
        return
    slug = norm_login(bot_login)
    thread = None
    if p.root_id:
        root = gh.r("GET", f"/pulls/comments/{p.root_id}")
        if norm_login(root["user"]["login"]) != slug:
            print("skip: not a reply to the reviewer")
            return
        for t in bot_threads(gh, p.pr, bot_login):
            ids = [c["databaseId"] for c in t["comments"]["nodes"]]
            if p.root_id in ids:
                thread = t
        if thread is None:
            print("skip: thread not found")
            return
        mine = sum(norm_login((c["author"] or {}).get("login", "")) == slug
                   for c in thread["comments"]["nodes"])
        if mine >= MAX_REPLIES_PER_THREAD and not p.learn:
            print("skip: reply limit reached in this thread")
            return
        conv = {"kind": "inline thread", "path": thread["path"],
                "line": thread["line"], "resolved": thread["isResolved"],
                "comments": [{"author": (c["author"] or {}).get("login"),
                              "by_you": norm_login((c["author"] or {})
                                                   .get("login", "")) == slug,
                              "body": c["body"]}
                             for c in thread["comments"]["nodes"]]}
    else:
        c = gh.r("GET", f"/issues/comments/{p.comment_id}")
        conv = {"kind": "comment on the PR",
                "comments": [{"author": c["user"]["login"], "by_you": False,
                              "body": c["body"]}]}
    safety = any(lb["name"] == "safety" for lb in pr["labels"])
    build_context(ctx, repo, trusted, pr["base"]["sha"], pr["head"]["sha"],
                  pr_info(pr, safety), [])
    (ctx / "conversation.json").write_text(json.dumps(conv, indent=2))
    prompt = fill((HERE / "prompts/reply.md").read_text(),
                  CONTEXT_DIR=str(ctx),
                  LEARNING=LEARNING_ON if p.learn else LEARNING_OFF,
                  GUIDE=(trusted / GUIDE_PATH).read_text())
    out = run_claude(prompt, reply_schema(p.learn), repo, ctx,
                     REPLY_MAX_TURNS, REPLY_TIMEOUT_MIN, "high")
    if not out.ok:
        how = "stopped at " if out.capped else "failed with "
        data = {"reply": f"I couldn't finish looking at this: the run "
                f"{how}{out.reason}.", "resolve": False}
    else:
        data = out.data
    reply = data["reply"].strip()
    learning = data.get("learning") or {}
    if p.learn and learning.get("remember"):
        try:
            url = open_learning_pr(gh, pr, p, learning, secrets)
            reply += f"\n\nI opened {url} to add this to the review guide."
        except RuntimeError as e:
            print(f"warning: learning PR failed: {e}", file=sys.stderr)
            reply += "\n\n(I couldn't open the learning PR; see the run log.)"
    reply = redact(reply, secrets)
    if thread is not None:
        gh.r("POST", f"/pulls/{p.pr}/comments/{p.root_id}/replies",
             {"body": reply})
        if data.get("resolve") and not thread["isResolved"]:
            resolve_thread(gh, thread)
            maybe_approve(gh, pr, bot_login)
    else:
        gh.r("POST", f"/issues/{p.pr}/comments", {"body": reply})


def open_learning_pr(gh: GitHub, pr: dict, p: Plan, learning: dict,
                     secrets: list[str]) -> str:
    repo = gh.r("GET", "")
    base = repo["default_branch"]
    branch = f"ai-review/learning-{p.comment_id}"
    sha = gh.r("GET", f"/git/ref/heads/{base}")["object"]["sha"]
    gh.r("POST", "/git/refs", {"ref": f"refs/heads/{branch}", "sha": sha})
    ref = base if gh.dry_run else branch
    cur = gh.r("GET", f"/contents/{GUIDE_PATH}?ref={ref}")
    text = base64.b64decode(cur["content"]).decode()
    source = (f"https://github.com/{gh.repo}/pull/{pr['number']}"
              f"#discussion_r{p.comment_id}" if p.root_id else
              f"https://github.com/{gh.repo}/pull/{pr['number']}"
              f"#issuecomment-{p.comment_id}")
    title = redact(learning["title"], secrets)
    new = add_learning(text, title, redact(learning["rule"], secrets),
                       source)
    gh.r("PUT", f"/contents/{GUIDE_PATH}",
         {"message": f"docs: add AI reviewer learning: {title}"[:72],
          "content": base64.b64encode(new.encode()).decode(),
          "sha": cur["sha"], "branch": branch})
    made = gh.r("POST", "/pulls", {
        "title": f"docs: add AI reviewer learning: {title}"[:100],
        "head": branch, "base": base,
        "body": (f"Adds a learning to the AI review guide, asked for in "
                 f"{source}.\n\n> {redact(learning['rule'], secrets)}\n\n"
                 f"HW test: not needed.")})
    if made:
        # The reviewer can't approve its own PR; ask the people directly.
        request_human_review(gh, made)
    return made.get("html_url", f"(dry run: {branch})")


# --------------------------------------------------------------------------
# Entry points


def cmd_run(args):
    event_name = os.environ["GITHUB_EVENT_NAME"]
    event = json.loads(Path(os.environ["GITHUB_EVENT_PATH"]).read_text())
    bot_login = os.environ["AI_REVIEW_BOT_LOGIN"]
    token = os.environ["GH_TOKEN"]
    p = plan(event_name, event, bot_login)
    print(f"plan: {p}")
    if p.mode == "skip":
        return
    gh = GitHub(token, os.environ["GITHUB_REPOSITORY"], args.dry_run)
    secrets = [token, os.environ.get("CLAUDE_CODE_OAUTH_TOKEN", "")]
    ctx = Path(os.environ.get("RUNNER_TEMP", tempfile.gettempdir())) \
        / "ai-review-context"
    repo, trusted = Path(args.repo).resolve(), Path(args.trusted).resolve()
    if p.mode == "review":
        do_review(gh, p.pr, bot_login, repo, trusted, ctx, secrets, p.full)
    else:
        do_reply(gh, p, bot_login, repo, trusted, ctx, secrets)


def cmd_local(args):
    """Reviews BASE...HEAD of a local checkout and prints what would be
    posted. For trying prompt or guide changes; needs a logged-in claude."""
    repo = Path(args.repo).resolve()
    trusted = Path(args.trusted).resolve()
    ctx = Path(tempfile.mkdtemp(prefix="ai-review-"))
    head = git(repo, "rev-parse", args.head).strip()
    base = git(repo, "rev-parse", args.base).strip()
    info = {"number": 0, "title": args.title, "body": "", "author": "local",
            "labels": ["safety"] if args.safety else [],
            "safety_mode": args.safety, "base_sha": base, "head_sha": head}
    diff, _ = build_context(ctx, repo, trusted, base, head, info, [])
    out = run_claude(review_prompt(trusted, ctx, args.safety), REVIEW_SCHEMA,
                     repo, ctx,
                     SAFETY_MAX_TURNS if args.safety else REVIEW_MAX_TURNS,
                     SAFETY_TIMEOUT_MIN if args.safety
                     else REVIEW_TIMEOUT_MIN,
                     "max" if args.safety else "high",
                     inherit_env=True)
    if not out.ok:
        print(f"NOT COMPLETED ({'cap' if out.capped else 'error'}): "
              f"{out.reason}. Would post a COMMENT review and not approve.")
        return
    data = out.data
    data["findings"], _ = scope_findings(data["findings"], None)
    inline, outside = place_findings(data["findings"],
                                     commentable_lines(diff))
    event = decide(data["findings"], 0, data["verdict"],
                   data["general_concern"], args.safety)
    counts = {s: sum(f["severity"] == s for f in data["findings"])
              for s in SEVERITIES}
    print(f"EVENT: {event}  (turns: {out.turns})\n")
    print(review_body(data, outside, event, args.safety, head, counts))
    for f in inline:
        print(f"\n--- inline {f['path']}:{f['line']} ---")
        print(finding_body(f, args.safety))
    shutil.rmtree(ctx, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    run = sub.add_parser("run", help="act on the GitHub Actions event")
    run.add_argument("--repo", default="pr",
                     help="PR head checkout (default: pr)")
    run.add_argument("--trusted", default="trusted",
                     help="default-branch checkout with the guide "
                     "(default: trusted)")
    run.add_argument("--dry-run", action="store_true",
                     help="print writes instead of making them")
    run.set_defaults(func=cmd_run)
    loc = sub.add_parser("local", help="review a local diff, post nothing")
    loc.add_argument("base")
    loc.add_argument("head")
    loc.add_argument("--repo", default=".")
    loc.add_argument("--trusted", default=".")
    loc.add_argument("--safety", action="store_true")
    loc.add_argument("--title", default="local review")
    loc.set_defaults(func=cmd_local)
    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
