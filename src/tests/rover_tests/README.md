# rover_tests

Builds and runs the tests of every package.

`src/tests` mirrors `src`: the tests of `src/<group>/<package>` are in `src/tests/<group>/<package>`. The helpers
the tests share are in `../rover_test_utils`.

## Run

```bash
./rover test                  # everything
./rover test rover_msgs       # one package
```

Every test file carries a layer marker: `unit`, `ros`, `rostest` or `sim`. `sim` tests need a simulator, run only
with `./rover test --layer sim`, and CI does not run them.

## Adding tests for a package

`./rover new` creates the suite with the package. For an existing package make the folder
`src/tests/<group>/<package>/`, add the package to the `test_depend` lines of `package.xml`, and run
`./rover check` to see what the package's contents require.
