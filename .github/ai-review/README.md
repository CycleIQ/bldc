# AI reviewer

A CodeRabbit-like reviewer for this repo (CycleIQ/bldc#72). Claude Opus, on
Dawid's Max subscription, reviews every ready-for-review pull request as a
GitHub App and approves or requests changes. Its approval counts towards the
two the `master` ruleset requires; Dawid's is the other.

| File | What |
| --- | --- |
| [`guide.md`](guide.md) | what the reviewer checks, by area, and its learnings |
| [`prompts/review.md`](prompts/review.md), [`prompts/reply.md`](prompts/reply.md) | the instructions for a review and for a reply |
| [`reviewer.py`](reviewer.py) | runs Claude, decides the verdict, posts to GitHub |
| [`test_reviewer.py`](test_reviewer.py) | unit tests (CI job "AI reviewer tests") |
| [`../workflows/ai-review.yml`](../workflows/ai-review.yml) | the workflow |

## What it does

| Event | Reviewer |
| --- | --- |
| PR opened, reopened, or marked ready for review | full review: a summary, inline comments, then Approve or Request changes |
| Push to a PR it has reviewed | follow-up review: checks its open threads and the commits since its last review (below) |
| Draft PR | nothing; the review starts at "Ready for review" |
| `safety` label added | full review in safety mode |
| Reply in one of its threads | re-checks the point against the current code, answers, and resolves the thread if the reply is right; if that was the last blocking thread on the current head, it approves without a new push |
| `@diffinitely review` in a PR comment | full review again |
| "remember ..." from Dawid, in a thread reply or in an `@diffinitely` PR comment | writes a general rule and opens a PR that adds it to the guide's Learnings section |
| Any other `@diffinitely` PR comment | answers it |

Findings are tagged `bug`, `safety`, `quality` or `perf`, with a severity
(`blocking`, `should-fix`, `nit`) and `uncertain` when the reviewer couldn't
confirm them. No one-click suggestions. Once it approves, it requests a
review from the people in `AI_REVIEW_REQUEST_REVIEWERS`.

It only talks to people with write access and to bots installed on the repo,
answers at most six times in one thread, and never reviews fork PRs (they get
no secrets) or its own PRs.

### Converging

A review should take one or two rounds, not a stream of new nits:

- Every review sees all its earlier threads, resolved ones included, and
  never raises a settled point again. Only a thread the reviewer resolved
  counts as settled; one resolved by someone else still counts as open. A finding the author defers to a later
  PR is accepted and resolved, unless it blocks.
- A follow-up review gets `since.patch`, the PR's files from the last
  reviewed head to the new one. The script drops its nits. Its `should-fix`
  findings on lines not added since then don't block: they are listed in
  the review body as "Not blocking". Only `blocking` findings can block on
  older code. A force-push that drops the
  reviewed commit gets a full review, and so does a PR whose last completed
  review ran in the other mode (for example normal mode, before the `safety`
  label was added) or that blocked for a reason not in a thread (a general
  concern, a finding outside the diff, or a request for changes with no
  blocking finding).
- Only the first three nits of a full review are posted.
- Comments and docs are never more than `nit` (comments stay minimal).
  Risks that depend on how later code might use this code go in the
  agent notes, not in findings; a defect in a function the PR adds is still a
  finding.

### What the review says

The visible review is for people: at most three sentences (in a follow-up,
only about the new commits), the findings count and the verdict. The detail
(walkthrough, traced paths, notes for later PRs) goes in a hidden
`<!-- ai-review:notes ... -->` block in the same body. GitHub doesn't show
it, but agents reading the review through the API do. A follow-up review
gets the earlier notes as `previous_notes.md` and builds on them.

### Who decides the verdict

Claude reads; the script decides. Claude gets Read, Grep and Glob in the PR
checkout and a context directory, and nothing else: no shell, no network, no
GitHub token, no settings or MCP servers from the checkout. It returns JSON
(`REVIEW_SCHEMA` in `reviewer.py`), and the script posts the review:

- Approve only if Claude says approve, no new finding blocks, no earlier
  blocking thread is still open, and there's no general concern. Claude can
  make a verdict stricter, never looser, except that a request for changes
  that rested only on findings the scope rules dropped becomes an approval.
- A finding blocks if it is `blocking`, or `should-fix` on a `safety` PR.
- Each comment carries a hidden marker with its severity, so later runs know
  which open threads still block.
- Inline comments go on lines in the diff; findings elsewhere go in the
  review body (and still block).
- Nothing that looks like a credential is ever posted.

The script, prompts and guide come from `master`, not from the PR, so a PR
can't change how it is itself reviewed. A change to them takes effect when it
merges.

### Caps

| Run | Turns | Time | Effort |
| --- | --- | --- | --- |
| Review | 80 | 30 min | high |
| Safety review | 150 | 50 min | max |
| Reply | 30 | 10 min | high |

A run that hits a cap, or fails (for example a subscription usage limit),
posts a comment saying so, dismisses the reviewer's earlier approval, and
does not approve. `@diffinitely review` retries. The caps can be changed with the
`AI_REVIEW_*` environment variables at the top of `reviewer.py`.

## Setup (Dawid)

1. **Create the App** on your account: Settings → Developer settings →
   GitHub Apps → New GitHub App.
   - Name: your choice; its slug is the `@<app>` handle (for example
     `dkomeza-reviewer`).
   - Homepage URL: any, for example this repo.
   - Webhook: untick **Active** (the workflow drives it).
   - Repository permissions: **Contents: Read and write** (an approval only
     counts from an account with write access, and learnings need a branch),
     **Pull requests: Read and write**, **Issues: Read and write** (PR
     comments), Metadata: Read.
   - Where can it be installed: **Any account**.
2. On the App's page: copy the **Client ID**, and **Generate a private key**
   (a `.pem` file).
3. **Install** the App on the CycleIQ org, only on `bldc`.
4. **Secrets and variables** on `CycleIQ/bldc`:

   ```sh
   claude setup-token        # prints a one-year OAuth token for your Max plan
   gh secret set CLAUDE_CODE_OAUTH_TOKEN -R CycleIQ/bldc       # paste it
   gh secret set AI_REVIEW_APP_PRIVATE_KEY -R CycleIQ/bldc < ~/Downloads/<app>.*.private-key.pem
   gh variable set AI_REVIEW_APP_CLIENT_ID -R CycleIQ/bldc --body '<Client ID>'
   gh variable set AI_REVIEW_REQUEST_REVIEWERS -R CycleIQ/bldc --body dkomeza
   ```

5. **Ruleset**: in the `Main` ruleset on `bldc`, set required approvals to
   2. Turning on "Dismiss stale pull request approvals when new commits are
   pushed" is recommended: the reviewer re-reviews every push anyway, and it
   stops an approval of an old commit from counting.

Then delete the `.pem` file.

## Try it locally

Review a local diff and print what would be posted, without GitHub (needs a
logged-in `claude`):

```sh
python3 .github/ai-review/reviewer.py local master my-branch [--safety]
```

Unit tests:

```sh
python3 -m unittest discover -s .github/ai-review -v
```
