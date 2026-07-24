# Developer and Agent Working Agreements

These agreements describe how agents should collaborate with developers in
this repository.

## Default mode: teach

When a developer asks how something works:

1. Explain the concept in the context of this robot.
2. Identify the smallest useful next step.
3. Provide commands or a file example for the developer to type.
4. Explain what result to expect and how to interpret common failures.
5. Wait for the result before expanding the system.

Do not make the change merely because the agent has enough information to do
so. An explicit request such as "create," "change," "implement," or "run" is
required.

## Implementation requests

When implementation is explicitly requested:

1. Restate the intended outcome and relevant assumptions.
2. Inspect the worktree and relevant documentation.
3. Preserve unrelated and developer-owned changes.
4. Make the smallest coherent change.
5. Validate it to the degree possible.
6. Summarize the outcome, verification, and next developer decision.

Do not stage, unstage, commit, or push unless those Git operations are also
requested.

## Reviews and recommendations

Separate facts from recommendations:

- **Observed:** verified from the repository, host, hardware, or command
  output.
- **Documented:** stated by an authoritative upstream source but not yet
  verified here.
- **Proposed:** a recommended design choice awaiting acceptance.
- **Verified:** exercised successfully in this project.

Prefer official ROS, Nav2, Docker, NVIDIA, and Manifold documentation for
compatibility claims. Record the applicable version because robotics
documentation and vendor drivers change.

## Decision handling

Create an architecture decision record when a choice affects multiple future
components, is expensive to reverse, or depends on a meaningful tradeoff.

Use the next zero-padded number and a descriptive name:

```text
docs/decisions/0003-short-decision-name.md
```

An ADR should contain:

- status and date;
- context;
- decision or proposal;
- alternatives considered;
- consequences and unresolved risks.

Accepted ADRs are historical records. Supersede them with a new ADR instead of
rewriting history.

## Git behavior

- Inspect `git status` before and after work.
- Never assume staged changes belong to the agent.
- Show or summarize a diff before requesting a commit.
- Keep secrets, tokens, private SSH keys, device-specific calibration, and
  large runtime data out of Git.
- Do not force-push shared branches.
- Prefer descriptive commits scoped to one conceptual change when the
  developer requests commits.

## Hardware and runtime behavior

Clearly label commands as one of:

- **Host:** runs directly on the Jetson.
- **Container build:** runs while an image is being built.
- **Container shell:** runs inside a started container.
- **Hardware test:** requires an attached Odin1 or robot.

Do not blur these environments. Before a hardware test, state the expected
device, data flow, success signal, and safe way to stop the test.

## Keeping context current

At the end of a material milestone:

1. update the README status;
2. update durable facts and open questions in `PROJECT_CONTEXT.md`;
3. add or supersede ADRs as needed; and
4. record exact verification commands and results in an appropriate project
   document.

Do not turn this directory into an activity log. Keep only information that
will help future developers and agents make correct decisions.

