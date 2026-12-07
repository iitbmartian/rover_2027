# Splitting a plan

| Wave | Holds |
|---|---|
| 0 | what other parts depend on: messages, public names, signatures |
| 1 onward | parts whose files differ and which import only finished code |
| last | the integration part |

- Registration files that several parts need (`CMakeLists.txt`, `package.xml`, `contract.yaml`, launch and config)
  belong to the integration part.
- C++ parts of one package run one after another: a half-written file breaks the neighbour's build.
- Coding splits less than reading. When two parts keep asking about each other, make them one.

## Table

| Part | Owns | Reads | Waits for | Tests |
|---|---|---|---|---|
| id | files it creates or edits | files it follows or calls | part ids | file and layer |

Test layers: [test:write](../../../../test/skills/write/SKILL.md#layers).

## Skills a brief names

| Part | Skill |
|---|---|
| node, launch, parameters | `ros2:nodes` |
| message, service, action | `ros2:interfaces` |
| a bug | `bug:fix`, with the failing test from `bug:hunt` |
| a port | `port:package` |
| board code | the matching `firmware` skill |
| any code file | `write:code-docs` |
