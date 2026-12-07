# Questions to always ask

Read the docs and the code first, then ask every topic of the route as chat polls. A topic the repository already
answers is asked as a confirmation, with that answer as the first option.

The first option of each question is the recommended default, taken from the repository, with the path that shows
it. For a topic the repository leaves open, say so in the question and recommend the safest choice.

Poll size, wording, assumptions and unanswered polls follow
[plan:work's poll rules](../../../../plan/skills/work/references/questions.md). Topics shared with `plan:work` are
asked once.

## New work

| Topic | Ask about | Default comes from |
|---|---|---|
| Purpose and use | the problem, who uses the result, when | related package READMEs |
| Interfaces and timing | data, units, rates, timing needs, language | existing messages and contracts, [nodes.md](../../../../../../docs/structure/nodes.md) |
| Safety and failure | lost input, a dead node, stop, limits, safe state | the closest existing node |
| Fit and targets | group, machine, sim or real, hardware, deadline, owner | [layout.md](../../../../../../docs/structure/layout.md), [targets.md](../../../../../../docs/structure/targets.md), `CODEOWNERS` |

Always confirm the language. The default is Python, and C++ where timing matters a lot.

## Porting

| Topic | Ask about | Recommended default |
|---|---|---|
| Source and version | where the old code is, which branch or copy runs on the rover | the team's shared default branch, cloned fresh; once inventoried, the commit in the notes |
| Keep or drop | each feature, mode, tool and parameter in doubt | keep all, as [docs/porting](../../../../../../docs/porting/README.md#keep-what-works) says |
| Known behaviour | what works, known bugs, tuned values, quirks | keep behaviour and tuned values, fix only listed bugs; the code shows what the person leaves out |
| Hardware and proof | devices involved, what shows the port works, who runs the hardware test | recorded outputs compared, hardware-only items listed as untested |

Each removal is listed by name and approved.
