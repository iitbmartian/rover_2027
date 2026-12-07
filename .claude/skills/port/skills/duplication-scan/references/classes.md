# Classes of copies

## Noise

Generated files match by design: lint tests (`test_copyright.py`, `test_flake8.py`, `test_pep257.py`), `setup.py`
and `package.xml` skeletons, `setup.cfg`, `resource/` markers. Name them in one line and move on.

## Classes

| Class | Looks like | Action |
|---|---|---|
| Exact copy | identical file or block | keep one, delete the other, repoint imports |
| Diverged copy | same origin, now different | diff, state what differs, choose the one to keep |
| Same logic, other home | PID, CAN framing or wheel geometry written twice | one shared library: `src/interfaces` for two or more packages, else the owning package |
| Same shape, other values | same structure, other constants | one implementation, values as parameters |
| Alike only | similar shape, other purpose | keep, with one line of reason |

## Worth extracting

- Extract when both sides must change together. Copies that may diverge on purpose stay apart.
- Glue under about 10 lines (imports, launch and logging setup) stays.
- Prefer a few larger extractions to many tiny helper modules.
