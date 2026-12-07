# New work

Take the steps in order. Files stay unchanged until step 5 is approved.

1. **Orient.** [Read the map](../SKILL.md#read-the-map).
2. **Search for what exists.** Search by name and by behaviour, as the
   [Reuse rules](../../../../code/skills/principles/SKILL.md#reuse) say. List what was found, with paths.
3. **Choose group and package.** Apply [layout.md](../../../../../../docs/structure/layout.md). Prefer an existing
   package.
4. **Plan.** Ask the [new package questions](questions.md#new-work), then follow
   [plan:work](../../../../plan/skills/work/SKILL.md). For ROS work, add
   [ros2:design](../../../../ros2/skills/design/SKILL.md).
5. **Approval.** The gate of `plan:work` decides.
6. **Build** with [execute:build](../../../../execute/skills/build/SKILL.md). The code follows [code:structure](../../../../code/skills/structure/SKILL.md),
   [code:principles](../../../../code/skills/principles/SKILL.md),
   [ros2:nodes](../../../../ros2/skills/nodes/SKILL.md) for nodes, and
   [write:code-docs](../../../../write/skills/code-docs/SKILL.md). Board code also follows
   [firmware:stm32-change](../../../../firmware/skills/stm32-change/SKILL.md) or
   [firmware:esp32-change](../../../../firmware/skills/esp32-change/SKILL.md).
7. **Verify** with [execute:verify](../../../../execute/skills/verify/SKILL.md), then
   [execute:review](../../../../execute/skills/review/SKILL.md). Each "Done when" check of the plan has a result, or
   names the person who runs it on hardware.
8. **Record in docs.** Put the lasting facts in the package README or under `docs/`.
9. **Close** as [the loop](loop.md) shows: git on request, then lessons.

## A new package

The plan creates a new package only after it names the closest existing packages and says why each is the wrong
home.

| Closest package | Its job | Why it is the wrong home |
|---|---|---|
| path found by search | from its README or code | a reason from [One package or several](../../../../../../docs/structure/layout.md#one-package-or-several) |
