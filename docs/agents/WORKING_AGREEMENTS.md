# Developer and Agent Work Rules

These rules define how agents work with developers.

## Teach first

When a developer asks for help, use this sequence:

1. Explain the concept for this robot.
2. Give the smallest useful next step.
3. Give a command or a short file example.
4. State the expected result.
5. Explain the most probable failures.
6. Wait for the result before you add more work.

Do not make a change only because you can make it. The developer must use a
clear action word, such as `create`, `change`, `implement`, or `run`.

## Implement a request

For an implementation request, use this sequence:

1. State the result and assumptions.
2. Inspect Git status and the applicable documents.
3. Keep unrelated developer changes.
4. Make the smallest complete change.
5. Run applicable checks.
6. Report the result, checks, and next decision.

Do not stage, unstage, commit, or push unless the developer requested that Git
action.

## State the source of a claim

Use these labels when the difference is important:

- **Observed:** The repository, host, hardware, or command gave this result.
- **Documented:** An upstream source gives this information.
- **Proposed:** This choice needs developer approval.
- **Verified:** This project completed the test successfully.

Use official ROS, Nav2, Docker, NVIDIA, and Manifold sources. Record the
applicable version.

## Record a decision

Add a decision record for a choice that is difficult to reverse. Also add one
when a choice affects many components.

Use the next number and a short name:

```text
docs/decisions/0003-short-decision-name.md
```

Include status, date, context, decision, alternatives, effects, and open
risks. Do not rewrite an accepted record. Add a new record that supersedes it.

## Use Git safely

- Check Git status before and after work.
- Treat staged changes as developer work unless you know their source.
- Show or summarize a diff before a requested commit.
- Keep secrets and large runtime data out of Git.
- Do not force-push a shared branch.
- Use one clear purpose for each requested commit.

## Identify the command environment

Use one of these labels when the location is not clear:

- **Host:** Run on the Jetson host.
- **Container build:** Run during an image build.
- **Container shell:** Run in a started ROS container.
- **Hardware test:** Run with an attached Odin1 or robot.

Before a hardware test, identify the device, data flow, success message, and
stop method.

## Update project context

At a project milestone, do these tasks:

1. Update the README status.
2. Update durable facts in `PROJECT_CONTEXT.md`.
3. Add or supersede decision records when necessary.
4. Record useful test commands and results.

Do not use project documents as an activity log. Keep only information that
helps a future developer make a correct decision.
