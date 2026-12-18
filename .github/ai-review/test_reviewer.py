"""Unit tests for reviewer.py. No network and no Claude.

Run from the repo root:
  python3 -m unittest discover -s .github/ai-review -v
"""

import json
import os
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import reviewer as rv

ROOT = Path(__file__).resolve().parents[2]
BOT = "cycleiq-reviewer[bot]"

DIFF = """\
diff --git a/applications/cycleIQ/core/walk.c b/applications/cycleIQ/core/walk.c
index 1111111..2222222 100644
--- a/applications/cycleIQ/core/walk.c
+++ b/applications/cycleIQ/core/walk.c
@@ -10,4 +10,5 @@ float walk_step(walk_t *w, float speed_kph)
 \tfloat err = w->target_kph - speed_kph;
-\tw->i += err;
+\tw->i += err * w->ki;
+\tw->i = clampf(w->i, 0.0f, w->i_max);
 \treturn w->i;
@@ -40,3 +41,3 @@ void walk_reset(walk_t *w)
 {
-\tw->i = 1;
+\tw->i = 0;
 }
diff --git a/old.c b/old.c
deleted file mode 100644
--- a/old.c
+++ /dev/null
@@ -1,2 +0,0 @@
-int a;
-int b;
diff --git a/applications/cycleIQ/new.h b/applications/cycleIQ/new.h
new file mode 100644
--- /dev/null
+++ b/applications/cycleIQ/new.h
@@ -0,0 +1,2 @@
+#pragma once
+int f(void);
"""


def finding(**kw):
    f = {"path": "applications/cycleIQ/core/walk.c", "line": 11,
         "category": "bug", "severity": "blocking", "confidence": "high",
         "title": "t", "body": "b"}
    f.update(kw)
    return f


def pr_event(action="opened", draft=False, fork=False, author="spoke[bot]",
             label=None):
    base = {"repo": {"full_name": "CycleIQ/bldc"}, "sha": "b" * 40}
    head = {"repo": {"full_name": "someone/bldc" if fork else
                     "CycleIQ/bldc"}, "sha": "h" * 40}
    ev = {"action": action, "pull_request": {
        "number": 5, "draft": draft, "base": base, "head": head,
        "user": {"login": author}}}
    if label:
        ev["label"] = {"name": label}
    return ev


class DiffTests(unittest.TestCase):
    def test_commentable_lines(self):
        lines = rv.commentable_lines(DIFF)
        walk = lines["applications/cycleIQ/core/walk.c"]
        # hunk 0: new lines 10..13 (context, two adds, context)
        self.assertEqual(sorted(walk), [10, 11, 12, 13, 41, 42, 43])
        self.assertEqual(walk[11], walk[13])
        self.assertNotEqual(walk[11], walk[42])
        self.assertNotIn("old.c", lines)
        self.assertEqual(sorted(lines["applications/cycleIQ/new.h"]), [1, 2])

    def test_place_findings(self):
        lines = rv.commentable_lines(DIFF)
        inside = finding(line=12)
        outside = finding(line=30)
        cross = finding(line=42, start_line=11)  # spans two hunks
        other_file = finding(path="motor/foc.c", line=1)
        inline, out = rv.place_findings(
            [inside, outside, cross, other_file], lines)
        self.assertEqual(len(inline), 2)
        self.assertNotIn("start_line", inline[1])  # range dropped, kept
        self.assertEqual(out, [outside, other_file])

    def test_added_lines_only(self):
        added = rv.commentable_lines(DIFF, added_only=True)
        walk = "applications/cycleIQ/core/walk.c"
        self.assertEqual(sorted(added[walk]), [11, 12, 42])
        self.assertEqual(sorted(added["applications/cycleIQ/new.h"]), [1, 2])

    def test_upstream_files(self):
        script = (ROOT / "scripts/update-upstream.sh").read_text()
        fork = rv.parse_fork_paths(script)
        self.assertIn("applications/cycleIQ", fork)
        self.assertIn(".github", fork)
        changed = ["applications/cycleIQ/core/walk.c", "motor/mcpwm_foc.c",
                   "applications/applications.mk", ".github/x.yml",
                   "applications/cycleIQX.c", "hwconf/cycleIQ/a/b.h"]
        self.assertEqual(rv.upstream_files(changed, fork),
                         ["motor/mcpwm_foc.c", "applications/applications.mk",
                          "applications/cycleIQX.c"])


class DecisionTests(unittest.TestCase):
    def test_blocking_requests_changes(self):
        self.assertEqual(rv.decide([finding()], 0, "approve", False, False),
                         "REQUEST_CHANGES")

    def test_clean_approves(self):
        self.assertEqual(rv.decide([finding(severity="nit")], 0, "approve",
                                   False, False), "APPROVE")

    def test_should_fix_blocks_only_in_safety_mode(self):
        f = [finding(severity="should-fix")]
        self.assertEqual(rv.decide(f, 0, "approve", False, False), "APPROVE")
        self.assertEqual(rv.decide(f, 0, "approve", False, True),
                         "REQUEST_CHANGES")

    def test_open_prior_thread_blocks(self):
        self.assertEqual(rv.decide([], 1, "approve", False, False),
                         "REQUEST_CHANGES")

    def test_model_can_only_be_stricter(self):
        self.assertEqual(rv.decide([], 0, "request_changes", False, False),
                         "REQUEST_CHANGES")
        self.assertEqual(rv.decide([], 0, "approve", True, False),
                         "REQUEST_CHANGES")

    def test_markers_round_trip(self):
        body = rv.finding_body(finding(severity="should-fix"), True)
        self.assertTrue(rv.read_marker(rv.FINDING_MARK, body)["blocks"])
        body = rv.finding_body(finding(severity="should-fix"), False)
        self.assertFalse(rv.read_marker(rv.FINDING_MARK, body)["blocks"])
        self.assertIsNone(rv.read_marker(rv.FINDING_MARK, "no marker"))


class NotesTests(unittest.TestCase):
    def test_footer_names_the_app(self):
        out = {"summary": "Short.", "verdict": "approve",
               "verdict_reason": "ok", "general_concern": False,
               "findings": [], "agent_notes": ""}
        body = rv.review_body(out, [], "APPROVE", False, "h" * 40, {},
                              slug="some-app")
        self.assertIn("`@some-app review`", body)
        self.assertNotIn("<app>", body)

    def test_notes_are_hidden_and_round_trip(self):
        out = {"summary": "Short.", "verdict": "approve",
               "verdict_reason": "ok", "general_concern": False,
               "findings": [],
               "agent_notes": "- traced `a.c`\n- x --> y <!-- z"}
        body = rv.review_body(out, [], "APPROVE", False, "h" * 40, {})
        notes = rv.read_notes(body)
        self.assertIn("traced `a.c`", notes)
        self.assertNotIn("--", notes)  # can't end the comment early
        visible = re.sub(r"<!--.*?-->", "", body, flags=re.S)
        self.assertNotIn("traced", visible)
        self.assertIn("Short.", visible)
        self.assertEqual(rv.read_marker(rv.REVIEW_MARK, body)["head"],
                         "h" * 40)

    def test_long_notes_are_truncated(self):
        out = {"summary": "s", "verdict": "approve", "verdict_reason": "r",
               "general_concern": False, "findings": [],
               "agent_notes": "x" * 100000}
        body = rv.review_body(out, [], "APPROVE", False, "h" * 40, {})
        self.assertLess(len(body), 30000)
        self.assertIn("[notes truncated]", rv.read_notes(body))

    def test_fallback_body_drops_notes(self):
        class Rejecting(FakeGitHub):
            def call(self, method, path, body=None, *a, **kw):
                if (method == "POST" and path.endswith("/reviews")
                        and body.get("comments")):
                    raise RuntimeError("422")
                return super().call(method, path, body, *a, **kw)
        gh = Rejecting()
        out = {"summary": "s", "verdict": "request_changes",
               "verdict_reason": "r", "general_concern": False,
               "findings": [finding()], "resolved_threads": [],
               "agent_notes": "detail"}
        rv.post_review(gh, PR, out, DIFF, [], False, BOT, [])
        posted = [w for w in gh.writes if w[1] == "/pulls/5/reviews"]
        self.assertEqual(len(posted), 1)
        self.assertNotIn(rv.NOTES_MARK, posted[0][2]["body"])

    def test_earlier_notes_skip_dropped_heads(self):
        def rev(head, notes):
            out = {"summary": "s", "verdict": "approve",
                   "verdict_reason": "r", "general_concern": False,
                   "findings": [], "agent_notes": notes}
            return {"body": rv.review_body(out, [], "APPROVE", False,
                                           head * 40, {})}
        text = rv.earlier_notes([rev("a", "gone"), rev("b", "kept")],
                                lambda h: h.startswith("b"))
        self.assertNotIn("gone", text)
        self.assertIn("kept", text)

    def test_no_notes_no_block(self):
        out = {"summary": "s", "verdict": "approve", "verdict_reason": "r",
               "general_concern": False, "findings": [], "agent_notes": ""}
        body = rv.review_body(out, [], "APPROVE", False, "h" * 40, {})
        self.assertNotIn(rv.NOTES_MARK, body)

    def test_earlier_notes_oldest_first(self):
        def rev(head, notes):
            out = {"summary": "s", "verdict": "approve",
                   "verdict_reason": "r", "general_concern": False,
                   "findings": [], "agent_notes": notes}
            return {"body": rv.review_body(out, [], "APPROVE", False,
                                           head * 40, {})}
        text = rv.earlier_notes([rev("a", "first"),
                                 {"body": "no notes"}, rev("b", "second")])
        self.assertLess(text.index("first"), text.index("second"))
        self.assertIn("Review of " + "a" * 12, text)


class ScopeTests(unittest.TestCase):
    def test_full_review_caps_nits(self):
        fs = [finding(severity="nit", title=str(i)) for i in range(5)]
        fs.append(finding(severity="should-fix"))
        kept, dropped = rv.scope_findings(fs, None)
        self.assertEqual([f["title"] for f in kept
                          if f["severity"] == "nit"], ["0", "1", "2"])
        self.assertEqual(len(dropped), 2)
        self.assertIn("should-fix", [f["severity"] for f in kept])

    def test_follow_up_keeps_blocking_and_new_should_fix_only(self):
        since = rv.commentable_lines(DIFF)
        walk = "applications/cycleIQ/core/walk.c"
        fs = [finding(severity="blocking", line=500),      # old code: kept
              finding(severity="should-fix", line=11),     # changed: kept
              finding(severity="should-fix", line=500),    # old code
              finding(severity="should-fix", path="x.c"),  # old file
              finding(severity="nit", line=11)]            # never
        kept, dropped = rv.scope_findings(fs, since)
        self.assertEqual([(f["severity"], f["path"], f["line"])
                          for f in kept],
                         [("blocking", walk, 500), ("should-fix", walk, 11)])
        self.assertEqual(len(dropped), 3)
        kept, _ = rv.scope_findings(fs, {})  # push changed nothing reviewed
        self.assertEqual([f["severity"] for f in kept], ["blocking"])

    def test_follow_up_drops_should_fix_on_context_lines(self):
        since = rv.commentable_lines(DIFF, added_only=True)
        kept, dropped = rv.scope_findings(
            [finding(severity="should-fix", line=10),   # context line
             finding(severity="should-fix", line=12)],  # added line
            since)
        self.assertEqual([f["line"] for f in kept], [12])
        self.assertEqual([f["line"] for f in dropped], [10])

    def test_last_reviewed_head_skips_capped_runs(self):
        reviews = [self.rev({"head": "a" * 40, "capped": False}),
                   {"body": "reply without a marker"},
                   self.rev({"head": "b" * 40, "capped": True})]
        self.assertEqual(rv.last_reviewed_head(reviews, False), "a" * 40)
        self.assertIsNone(rv.last_reviewed_head(reviews[1:], False))

    def test_safety_pr_needs_a_safety_review_before_a_follow_up(self):
        normal = self.rev({"head": "a" * 40, "capped": False,
                           "safety": False})
        self.assertIsNone(rv.last_reviewed_head([normal], True))
        safety = self.rev({"head": "b" * 40, "capped": False,
                           "safety": True})
        capped = self.rev({"head": "c" * 40, "capped": True,
                           "safety": True})
        self.assertEqual(rv.last_reviewed_head([normal, safety, capped],
                                               True), "b" * 40)
        self.assertIsNone(rv.last_reviewed_head([normal, capped], True))

    def test_body_only_blockers_force_a_full_review(self):
        for extra in ({"outside_blocking": 1}, {"general_concern": True},
                      {"bare_request": True}):
            meta = {"head": "a" * 40, "capped": False, "safety": False}
            meta.update(extra)
            self.assertIsNone(rv.last_reviewed_head([self.rev(meta)], False),
                              extra)

    @staticmethod
    def rev(meta):
        return {"body": "x " + rv.marker(rv.REVIEW_MARK, meta)}


class ContextTests(unittest.TestCase):
    def test_follow_up_context(self):
        import subprocess
        with tempfile.TemporaryDirectory() as d:
            repo, ctx = Path(d) / "r", Path(d) / "ctx"
            repo.mkdir()

            def g(*a):
                return subprocess.run(
                    ["git", "-C", str(repo), "-c", "user.name=t",
                     "-c", "user.email=t@t", *a], check=True,
                    capture_output=True, text=True).stdout.strip()
            g("init", "-q")
            (repo / "a.c").write_text("int a;\n")
            (repo / "other.c").write_text("int o;\n")
            g("add", "."), g("commit", "-qm", "base")
            base = g("rev-parse", "HEAD")
            (repo / "a.c").write_text("int a;\nint b;\n")
            g("commit", "-qam", "first")
            first = g("rev-parse", "HEAD")
            (repo / "a.c").write_text("int a;\nint b;\nint c;\n")
            (repo / "other.c").write_text("int o2;\n")  # e.g. a master merge
            g("commit", "-qam", "second")
            head = g("rev-parse", "HEAD")
            self.assertTrue(rv.is_ancestor(repo, first, head))
            self.assertFalse(rv.is_ancestor(repo, head, first))
            (repo / "other.c").write_text("int o;\n")
            g("commit", "-qam", "revert other")
            head = g("rev-parse", "HEAD")
            t = thread("T1", 11, resolved=True)
            t.update(path="a.c", line=2)
            diff, since = rv.build_context(ctx, repo, repo, base, head, {},
                                           [t], first)
            self.assertIn("+int b;", diff)
            self.assertIn("+int c;", since)
            self.assertNotIn("other.c", since)
            self.assertEqual(rv.commentable_lines(since)["a.c"].keys(),
                             {1, 2, 3})
            threads = json.loads((ctx / "threads.json").read_text())
            self.assertEqual([(x["thread_id"], x["resolved"])
                              for x in threads], [("T1", True)])
            self.assertIn("int c", (ctx / "since.patch").read_text())


class PlanTests(unittest.TestCase):
    def test_pull_request(self):
        self.assertEqual(rv.plan("pull_request", pr_event(), BOT).mode,
                         "review")
        self.assertEqual(rv.plan("pull_request",
                                 pr_event("ready_for_review"), BOT).mode,
                         "review")
        self.assertEqual(rv.plan("pull_request", pr_event(draft=True),
                                 BOT).reason, "draft")
        self.assertEqual(rv.plan("pull_request", pr_event(fork=True),
                                 BOT).mode, "skip")
        self.assertEqual(rv.plan("pull_request",
                                 pr_event(author=BOT), BOT).reason, "own PR")
        self.assertEqual(rv.plan("pull_request",
                                 pr_event("labeled", label="safety"),
                                 BOT).mode, "review")
        self.assertEqual(rv.plan("pull_request",
                                 pr_event("labeled", label="docs"),
                                 BOT).mode, "skip")
        self.assertEqual(rv.plan("pull_request", pr_event("closed"),
                                 BOT).mode, "skip")

    def test_only_a_push_gets_a_follow_up_review(self):
        for action in ("opened", "reopened", "ready_for_review"):
            self.assertTrue(rv.plan("pull_request", pr_event(action),
                                    BOT).full, action)
        self.assertTrue(rv.plan("pull_request",
                                pr_event("labeled", label="safety"),
                                BOT).full)
        self.assertFalse(rv.plan("pull_request", pr_event("synchronize"),
                                 BOT).full)

    def review_comment(self, body="fixed", reply_to=99, login="dkomeza",
                       assoc="OWNER", utype="User"):
        return {"action": "created",
                "pull_request": {"number": 5, "draft": False},
                "comment": {"id": 100, "body": body,
                            "in_reply_to_id": reply_to,
                            "author_association": assoc,
                            "user": {"login": login, "type": utype}}}

    def test_thread_reply(self):
        p = rv.plan("pull_request_review_comment", self.review_comment(), BOT)
        self.assertEqual((p.mode, p.root_id, p.learn), ("reply", 99, False))
        p = rv.plan("pull_request_review_comment",
                    self.review_comment(reply_to=None), BOT)
        self.assertEqual(p.mode, "skip")
        p = rv.plan("pull_request_review_comment",
                    self.review_comment(login=BOT, utype="Bot"), BOT)
        self.assertEqual(p.reason, "own comment")
        # Another bot (an agent) can talk to the reviewer.
        p = rv.plan("pull_request_review_comment",
                    self.review_comment(login="spoke[bot]", utype="Bot",
                                        assoc="NONE"), BOT)
        self.assertEqual(p.mode, "reply")

    def test_learning_only_for_trusted_people(self):
        p = rv.plan("pull_request_review_comment",
                    self.review_comment("Remember this for next time"), BOT)
        self.assertTrue(p.learn)
        p = rv.plan("pull_request_review_comment",
                    self.review_comment("remember this", login="spoke[bot]",
                                        utype="Bot", assoc="NONE"), BOT)
        self.assertFalse(p.learn)
        p = rv.plan("pull_request_review_comment",
                    self.review_comment("remember this", login="x",
                                        assoc="CONTRIBUTOR"), BOT)
        self.assertFalse(p.learn)

    def test_strangers_are_ignored(self):
        p = rv.plan("pull_request_review_comment",
                    self.review_comment(login="x", assoc="NONE"), BOT)
        self.assertEqual(p.mode, "skip")
        ev = self.issue_comment("@cycleiq-reviewer review")
        ev["comment"]["author_association"] = "NONE"
        self.assertEqual(rv.plan("issue_comment", ev, BOT).mode, "skip")

    def issue_comment(self, body, pr=True):
        issue = {"number": 5}
        if pr:
            issue["pull_request"] = {}
        return {"action": "created", "issue": issue,
                "comment": {"id": 7, "body": body,
                            "author_association": "OWNER",
                            "user": {"login": "dkomeza", "type": "User"}}}

    def test_pr_comments(self):
        p = rv.plan("issue_comment",
                    self.issue_comment("@cycleiq-reviewer review"), BOT)
        self.assertEqual(p.mode, "review")
        p = rv.plan("issue_comment", self.issue_comment(
            "@cycleiq-reviewer remember: never sleep in the CAN callback"),
            BOT)
        self.assertEqual((p.mode, p.learn, p.root_id), ("reply", True, 0))
        p = rv.plan("issue_comment", self.issue_comment("please review"),
                    BOT)
        self.assertEqual(p.mode, "skip")
        p = rv.plan("issue_comment",
                    self.issue_comment("@cycleiq-reviewer review", pr=False),
                    BOT)
        self.assertEqual(p.mode, "skip")


class TextTests(unittest.TestCase):
    def test_redact(self):
        text = "token sk-ant-oat01-abcdefghijklmnop and ghs_" + "a" * 36 \
            + " and secretvalue123"
        out = rv.redact(text, ["secretvalue123"])
        self.assertNotIn("sk-ant", out)
        self.assertNotIn("ghs_", out)
        self.assertNotIn("secretvalue123", out)

    def test_add_learning(self):
        guide = (ROOT / rv.GUIDE_PATH).read_text()
        self.assertIn(rv.LEARNINGS_MARKER, guide)
        new = rv.add_learning(guide, "No sleeps in callbacks.",
                              "Callbacks  run in\nanother thread.",
                              "https://x/1")
        self.assertTrue(new.endswith(
            "- **No sleeps in callbacks.** Callbacks run in another thread. "
            "([source](https://x/1))\n"))
        self.assertTrue(new.startswith(guide.rstrip("\n")))

    def test_prompts_have_no_unfilled_placeholders(self):
        guide = (ROOT / rv.GUIDE_PATH).read_text()
        for name, extra in (("review.md", {"MODE": "m", "SCOPE": "s"}),
                            ("reply.md", {"LEARNING": "l"})):
            text = rv.fill((rv.HERE / "prompts" / name).read_text(),
                           CONTEXT_DIR="/ctx", GUIDE=guide, **extra)
            self.assertNotIn("{{", text, name)


class FakeGitHub(rv.GitHub):
    """Records writes; answers reads from a dict."""

    def __init__(self, reads=None, threads=None):
        super().__init__("tok", "CycleIQ/bldc")
        self.reads = reads or {}
        self.threads = threads or []
        self.writes = []

    def call(self, method, path, body=None, accept=None):
        if path == "/graphql":
            q = body["query"].lstrip()
            if q.startswith("mutation"):
                kind = "UNRESOLVE" if "unresolve" in q else "RESOLVE"
                self.writes.append((kind, body["variables"]["id"]))
                return {"data": {}}
            return {"data": {"repository": {"pullRequest": {"reviewThreads": {
                "pageInfo": {"hasNextPage": False, "endCursor": None},
                "nodes": self.threads}}}}}
        if method == "GET":
            key = path.replace("/repos/CycleIQ/bldc", "").split("?")[0]
            return self.reads.get(key, [])
        self.writes.append((method, path.replace("/repos/CycleIQ/bldc", ""),
                            body))
        return {}


def thread(tid, root_id, blocks=True, resolved=False,
           author="cycleiq-reviewer", resolved_by=None):
    body = rv.finding_body(finding(severity="blocking" if blocks else "nit"),
                           False)
    by = resolved_by or author
    return {"id": tid, "isResolved": resolved, "isOutdated": False,
            "resolvedBy": {"login": by} if resolved else None,
            "path": "a.c", "line": 1,
            "comments": {"nodes": [{"databaseId": root_id,
                                    "author": {"login": author},
                                    "body": body, "createdAt": ""}]}}


PR = {"number": 5, "title": "t", "body": "", "state": "open", "draft": False,
      "user": {"login": "spoke[bot]"}, "labels": [],
      "base": {"sha": "b" * 40}, "head": {"sha": "h" * 40}}


class PostingTests(unittest.TestCase):
    def setUp(self):
        os.environ["AI_REVIEW_REQUEST_REVIEWERS"] = "dkomeza"

    def review_out(self, **kw):
        out = {"summary": "s", "findings": [], "resolved_threads": [],
               "verdict": "approve", "verdict_reason": "r",
               "general_concern": False}
        out.update(kw)
        return out

    def test_clean_review_approves_and_requests_human(self):
        gh = FakeGitHub()
        rv.post_review(gh, PR, self.review_out(), DIFF, [], False, BOT, [])
        posts = [w for w in gh.writes if w[1] == "/pulls/5/reviews"]
        self.assertEqual(posts[0][2]["event"], "APPROVE")
        self.assertEqual(posts[0][2]["commit_id"], "h" * 40)
        self.assertIn(("POST", "/pulls/5/requested_reviewers",
                       {"reviewers": ["dkomeza"]}), gh.writes)
        meta = rv.read_marker(rv.REVIEW_MARK, posts[0][2]["body"])
        self.assertIs(meta["safety"], False)

    def test_findings_inline_and_outside(self):
        gh = FakeGitHub()
        out = self.review_out(findings=[finding(), finding(line=200)],
                              verdict="request_changes")
        rv.post_review(gh, PR, out, DIFF, [], False, BOT, [])
        payload = next(w for w in gh.writes if w[1] == "/pulls/5/reviews")[2]
        self.assertEqual(payload["event"], "REQUEST_CHANGES")
        self.assertEqual(len(payload["comments"]), 1)
        self.assertIn("Findings outside the diff", payload["body"])
        meta = rv.read_marker(rv.REVIEW_MARK, payload["body"])
        self.assertEqual(meta["outside_blocking"], 1)
        self.assertNotIn("/pulls/5/requested_reviewers",
                         [w[1] for w in gh.writes])

    def test_bare_request_is_marked(self):
        for findings, verdict, bare in (([], "request_changes", True),
                                        ([finding()], "request_changes",
                                         False),
                                        ([], "approve", False)):
            gh = FakeGitHub()
            rv.post_review(gh, PR, self.review_out(findings=findings,
                                                   verdict=verdict),
                           DIFF, [], False, BOT, [])
            body = next(w for w in gh.writes
                        if w[1] == "/pulls/5/reviews")[2]["body"]
            self.assertIs(rv.read_marker(rv.REVIEW_MARK, body)
                          ["bare_request"], bare)

    def test_thread_resolved_by_someone_else_stays_open(self):
        gh = FakeGitHub(threads=[thread("T1", 11, resolved=True),
                                 thread("T2", 12, resolved=True,
                                        resolved_by="cycleiq-spoke")])
        threads = {t["id"]: t["isResolved"]
                   for t in rv.bot_threads(gh, 5, BOT)}
        self.assertEqual(threads, {"T1": True, "T2": False})
        gh = FakeGitHub(reads={"/pulls/5/reviews": [self.last_review()]},
                        threads=[thread("T2", 12, resolved=True,
                                        resolved_by="cycleiq-spoke")])
        rv.maybe_approve(gh, PR, BOT)
        self.assertEqual(gh.writes, [])

    def test_reviewer_takes_over_a_hand_resolved_thread(self):
        gh = FakeGitHub(threads=[thread("T1", 11, resolved=True,
                                        resolved_by="cycleiq-spoke"),
                                 thread("T2", 12)])
        threads = rv.bot_threads(gh, 5, BOT)
        out = self.review_out(resolved_threads=[
            {"thread_id": "T1", "reason": "fixed"},
            {"thread_id": "T2", "reason": "fixed"}])
        rv.post_review(gh, PR, out, DIFF, threads, False, BOT, [])
        marks = [w for w in gh.writes if w[0] in ("RESOLVE", "UNRESOLVE")]
        self.assertEqual(marks, [("UNRESOLVE", "T1"), ("RESOLVE", "T1"),
                                 ("RESOLVE", "T2")])

    def test_follow_up_approves_past_old_should_fix_on_safety_pr(self):
        gh = FakeGitHub()
        out = self.review_out(findings=[finding(severity="should-fix",
                                                line=500)],
                              verdict="request_changes")
        rv.post_review(gh, PR, out, DIFF, [], True, BOT, [], since_lines={})
        payload = next(w for w in gh.writes if w[1] == "/pulls/5/reviews")[2]
        # The request rested only on the dropped finding.
        self.assertEqual(payload["event"], "APPROVE")
        self.assertEqual(payload["comments"], [])
        self.assertNotIn("Findings outside the diff", payload["body"])
        self.assertIn("Not blocking (code outside the new commits)",
                      payload["body"])
        self.assertIn("asked only for code outside", payload["body"])
        self.assertNotIn("_r_", payload["body"])  # Claude's reason replaced
        meta = rv.read_marker(rv.REVIEW_MARK, payload["body"])
        self.assertEqual(meta["outside_blocking"], 0)

    def test_override_text_only_on_approval(self):
        gh = FakeGitHub(threads=[thread("T1", 11)])  # still blocks
        threads = rv.bot_threads(gh, 5, BOT)
        out = self.review_out(findings=[finding(severity="should-fix",
                                                line=500)],
                              verdict="request_changes")
        rv.post_review(gh, PR, out, DIFF, threads, True, BOT, [],
                       since_lines={})
        payload = next(w for w in gh.writes if w[1] == "/pulls/5/reviews")[2]
        self.assertEqual(payload["event"], "REQUEST_CHANGES")
        self.assertNotIn("asked only for code outside", payload["body"])

    def test_follow_up_keeps_other_reasons_to_block(self):
        dropped = finding(severity="should-fix", line=500)
        for extra in ({"general_concern": True},
                      {"findings": [dropped, finding(line=500)]}):
            gh = FakeGitHub()
            out = self.review_out(findings=[dropped],
                                  verdict="request_changes")
            out.update(extra)
            rv.post_review(gh, PR, out, DIFF, [], True, BOT, [],
                           since_lines={})
            payload = next(w for w in gh.writes
                           if w[1] == "/pulls/5/reviews")[2]
            self.assertEqual(payload["event"], "REQUEST_CHANGES", extra)
        gh = FakeGitHub()  # a bare request, nothing dropped, still stands
        rv.post_review(gh, PR, self.review_out(verdict="request_changes"),
                       DIFF, [], True, BOT, [], since_lines={})
        payload = next(w for w in gh.writes if w[1] == "/pulls/5/reviews")[2]
        self.assertEqual(payload["event"], "REQUEST_CHANGES")

    def test_resolves_fixed_threads_and_counts_open_ones(self):
        gh = FakeGitHub(threads=[thread("T1", 11), thread("T2", 12),
                                 thread("T3", 13, author="dkomeza")])
        threads = rv.bot_threads(gh, 5, BOT)
        self.assertEqual([t["id"] for t in threads], ["T1", "T2"])
        out = self.review_out(resolved_threads=[
            {"thread_id": "T1", "reason": "fixed"},
            {"thread_id": "NOT-OURS", "reason": "x"}])
        rv.post_review(gh, PR, out, DIFF, threads, False, BOT, [])
        self.assertIn(("RESOLVE", "T1"), gh.writes)
        self.assertNotIn(("RESOLVE", "NOT-OURS"), gh.writes)
        payload = next(w for w in gh.writes if w[1] == "/pulls/5/reviews")[2]
        self.assertEqual(payload["event"], "REQUEST_CHANGES")  # T2 open

    def test_incomplete_run_never_approves(self):
        gh = FakeGitHub(reads={"/pulls/5/reviews": [
            {"id": 1, "state": "APPROVED", "user": {"login": BOT}},
            {"id": 2, "state": "APPROVED", "user": {"login": "dkomeza"}}]})
        rv.post_incomplete(gh, 5, "h" * 40, BOT,
                           rv.Outcome(False, capped=True,
                                      reason="the 80-turn cap"))
        self.assertEqual(gh.writes[0][0:2],
                         ("PUT", "/pulls/5/reviews/1/dismissals"))
        self.assertEqual(len([w for w in gh.writes if "dismissals" in w[1]]),
                         1)  # only our own approval
        review = gh.writes[-1][2]
        self.assertEqual(review["event"], "COMMENT")
        self.assertIn("80-turn cap", review["body"])

    def last_review(self, **meta):
        m = {"head": "h" * 40, "general_concern": False,
             "outside_blocking": 0, "capped": False}
        m.update(meta)
        return {"id": 9, "state": "CHANGES_REQUESTED", "commit_id": "h" * 40,
                "user": {"login": BOT},
                "body": "x " + rv.marker(rv.REVIEW_MARK, m)}

    def test_approve_after_discussion(self):
        gh = FakeGitHub(reads={"/pulls/5/reviews": [self.last_review()]},
                        threads=[thread("T1", 11, resolved=True),
                                 thread("T2", 12, blocks=False)])
        rv.maybe_approve(gh, PR, BOT)
        events = [w[2]["event"] for w in gh.writes
                  if w[1] == "/pulls/5/reviews"]
        self.assertEqual(events, ["APPROVE"])

    def test_approve_after_discussion_keeps_the_mode(self):
        gh = FakeGitHub(reads={"/pulls/5/reviews":
                               [self.last_review(safety=True)]})
        rv.maybe_approve(gh, PR, BOT)
        body = next(w for w in gh.writes if w[1] == "/pulls/5/reviews")[2]
        self.assertIs(rv.read_marker(rv.REVIEW_MARK, body["body"])["safety"],
                      True)

    def test_no_approve_while_blocking_thread_open(self):
        gh = FakeGitHub(reads={"/pulls/5/reviews": [self.last_review()]},
                        threads=[thread("T1", 11)])
        rv.maybe_approve(gh, PR, BOT)
        self.assertEqual(gh.writes, [])

    def test_no_approve_on_old_head_cap_or_general_concern(self):
        for meta in ({"head": "o" * 40}, {"capped": True},
                     {"general_concern": True}, {"outside_blocking": 1},
                     {"bare_request": True}):
            gh = FakeGitHub(reads={"/pulls/5/reviews":
                                   [self.last_review(**meta)]})
            rv.maybe_approve(gh, PR, BOT)
            self.assertEqual(gh.writes, [], meta)


class ClaudeRunnerTests(unittest.TestCase):
    """run_claude against a stub 'claude' that prints a canned result."""

    def run_stub(self, result, sleep=0, timeout_min=1):
        with tempfile.TemporaryDirectory() as d:
            stub = Path(d) / "claude"
            stub.write_text("#!/bin/sh\n"
                            f"sleep {sleep}\n"
                            f"cat <<'EOF'\n{json.dumps(result)}\nEOF\n")
            stub.chmod(0o755)
            os.environ["CLAUDE_BIN"] = str(stub)
            try:
                return rv.run_claude("p", {}, Path(d), Path(d), 5, timeout_min,
                                     "high")
            finally:
                del os.environ["CLAUDE_BIN"]

    def test_success(self):
        out = self.run_stub({"subtype": "success", "is_error": False,
                             "num_turns": 3, "structured_output": {"a": 1}})
        self.assertTrue(out.ok)
        self.assertEqual(out.data, {"a": 1})

    def test_turn_cap(self):
        out = self.run_stub({"subtype": "error_max_turns", "num_turns": 5})
        self.assertTrue(out.capped)
        self.assertFalse(out.ok)

    def test_time_cap(self):
        out = self.run_stub({}, sleep=5, timeout_min=0.02)
        self.assertTrue(out.capped)
        self.assertIn("time cap", out.reason)

    def test_api_error(self):
        out = self.run_stub({"subtype": "success", "is_error": True,
                             "result": "rate limited"})
        self.assertFalse(out.ok)
        self.assertFalse(out.capped)

    def test_no_structured_output(self):
        out = self.run_stub({"subtype": "success", "is_error": False})
        self.assertFalse(out.ok)

    def test_env_is_minimal(self):
        os.environ["GH_TOKEN"] = "should-not-leak"
        try:
            env = rv.claude_env(False)
        finally:
            del os.environ["GH_TOKEN"]
        self.assertNotIn("GH_TOKEN", env)


class WorkflowTests(unittest.TestCase):
    def test_workflow_is_valid_yaml(self):
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML not installed")
        import yaml
        wf = yaml.safe_load((ROOT / ".github/workflows/ai-review.yml")
                            .read_text())
        self.assertIn("ai-review", wf["jobs"])


if __name__ == "__main__":
    unittest.main()
