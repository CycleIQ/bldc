## Safety review

This PR is labelled `safety`: it changes how the motor behaves for the rider.
`should-fix` findings block too, so use that severity only for what the
guide lists under it, never for comments or wording. Take the time to trace
every path to the motor command.

- Trace every path from each input the change touches to the motor command,
  including startup, OFF, fault latch and stale input. State the worst case.
  The output check catches only invalid or over-limit commands, so follow a
  wrong but plausible one too.
- Check each limit and timeout against `spec.md`, with units.
- Check the PR explains each behaviour change and has tests for the edges
  (exactly at the limit, just above, stale, NaN). An unexplained behaviour
  change is a `should-fix`.
- Only approve when you would ride on it.
