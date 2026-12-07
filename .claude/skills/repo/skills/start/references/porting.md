# Porting

[docs/porting](../../../../../../docs/porting/README.md) holds the phases, the plan template and the rule on what
may be removed. Files in the repository stay unchanged until step 8 is approved, apart from the proposed plan.

1. **Orient.** [Read the map](../SKILL.md#read-the-map) and `docs/porting/`. Ask the
   [porting questions](questions.md#porting) as the reading raises them.
2. **Inventory the old code.** [port:inventory](../../../../port/skills/inventory/SKILL.md).
3. **Map each part to a home.** Give every node, module, tool, config and launch file an existing package or a new
   one. A new package meets the rule in [A new package](new-work.md#a-new-package).
4. **Find duplicates.** [port:duplication-scan](../../../../port/skills/duplication-scan/SKILL.md), within the old
   code and against this repository.
5. **Review the design and hunt bugs** in the old code with
   [code:design-review](../../../../code/skills/design-review/SKILL.md) and
   [bug:hunt](../../../../bug/skills/hunt/SKILL.md).
6. **Record old behaviour.** [code:characterize](../../../../code/skills/characterize/SKILL.md).
7. **Plan** in `docs/porting/`, with [plan:work](../../../../plan/skills/work/SKILL.md).
8. **Approval.** The gate of `plan:work` decides. Each removal is approved by name.
9. **Port** the approved items with [execute:build](../../../../execute/skills/build/SKILL.md), whose writers load
   [port:package](../../../../port/skills/package/SKILL.md).
10. **Verify** with [execute:verify](../../../../execute/skills/verify/SKILL.md) and
   [port:verify](../../../../port/skills/verify/SKILL.md), then
   [execute:review](../../../../execute/skills/review/SKILL.md). Record each item's result in the plan.
11. **Record in docs and close** as [the loop](loop.md) shows.
