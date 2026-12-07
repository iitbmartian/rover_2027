# Assets in git, and tests

## Settings that git needs

Project Settings, Editor: Asset Serialization **Force Text**. Version Control: **Visible Meta Files**.

## Scenes, prefabs, .meta

- Commit an asset and its `.meta` together, folders included. Moving them:
  [folders and .meta](../../../../code/skills/structure/references/unity.md).
- Keep reusable objects as prefabs, so a change touches a small file and scenes hold instances and overrides.
- One person edits a given scene at a time. Say so in the team channel or PR.
- Before committing, read the diff. Saving can rewrite unrelated values: keep only the intended ones.
- Exiting Play mode discards changes made during Play. Edit values after stopping.

## Merge

Unity ships UnityYAMLMerge for scenes and prefabs, in `<editor>/Data/Tools/`. A personal git config:

```
[merge]
    tool = unityyamlmerge
[mergetool "unityyamlmerge"]
    trustExitCode = false
    cmd = '<path to UnityYAMLMerge>' merge -p "$BASE" "$REMOTE" "$LOCAL" "$MERGED"
```

Run `git mergetool` on the conflicted file, then open the scene and check references. When the tool leaves
conflicts, take one side whole and redo the other change in the editor. Configuration unverified.
General conflict steps: [sync](../../../../git/skills/hygiene/references/sync.md).

## Large files

Which types go to LFS and how to check them: [LFS](../../../../git/skills/hygiene/references/lfs.md). A new
binary type (audio, `.exr`, `.psd`) needs its pattern before the first `git add`. A mesh that imports empty is
often an LFS pointer.

## Tests

The Unity Test Framework (`com.unity.test-framework`) runs NUnit tests.

| Mode | For | Example |
|---|---|---|
| Edit mode | plain classes, editor scripts, asset checks | a limiter step, every script in a prefab resolves |
| Play mode | lifecycle, physics, coroutines (`[UnityTest]`) | a joint reaches its target after N steps |

A test assembly can reference code that has its own `.asmdef`, while code in the default `Assembly-CSharp` stays
out of reach. So first give the logic folder an `.asmdef`, then create the tests with **Assets > Create >
Testing > Test Assembly Folder**. Check for existing `.asmdef` files, and plan the first one as its own change.

```csharp
using NUnit.Framework;

public class RateLimiterTest
{
    [Test]
    public void StepIsBoundedByRate()
    {
        Assert.AreEqual(0.2, new RateLimiter(2.0).Step(5.0, 0.1), 1e-12);
    }
}
```

Run in **Window > General > Test Runner**, or headless with the project closed in the editor:

```bash
<editor>/Unity -batchmode -projectPath <project> -runTests -testPlatform EditMode \
  -testResults <absolute path>/results.xml -logFile -
```

The `-quit` argument is unsupported during test runs, so leave it out. Add `-testPlatform PlayMode` for Play mode. Commands and
example unverified.

Physics results vary between machines and step sizes, so assert with tolerances over a stated duration. Longer
scenario runs use a headless build of a scene, as in the project's
[acceptance suite](../../../../../../src/simulation/rover_unity/project/Tools/RoverAcceptance/README.md).

## Sources

- [Smart merge](https://docs.unity3d.com/6000.1/Documentation/Manual/SmartMerge.html)
- [Test assemblies](https://docs.unity3d.com/Packages/com.unity.test-framework@1.5/manual/workflow-create-test-assembly.html)
- [Test command line](https://docs.unity3d.com/Packages/com.unity.test-framework@1.5/manual/reference-command-line.html)
