# C# in Unity

## Feature folders

`Assets/Scripts/<Feature>/` holds the MonoBehaviour and the plain classes it calls. The MonoBehaviour handles
Unity messages and ROS. The plain class holds the maths, so a test can run it.

## .meta files

Every asset and folder has a `.meta` file with the id that scenes and prefabs refer to. Move both together,
in the Unity editor or with `git mv` on each.

**A script moved without its `.meta` gets a new id, and scenes and prefabs lose the reference.** Open the scene
after the move and look for missing scripts.

## Assemblies

An `.asmdef` covers its folder and everything below, up to the next `.asmdef`. Moving a script across that line
changes what it can reference. Check the console after the move.

## Paths outside Unity

Tools under `project/Tools/` and Python parity scripts may name a C# file by path. Search for the file name.
