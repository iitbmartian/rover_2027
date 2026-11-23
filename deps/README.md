# deps

Third-party sources that are not ours, pinned for `vcs import`. One `.repos` file per vendor so two
people never edit the same file. Every entry pins a tag or a full commit SHA, never a branch.

```bash
mkdir -p src/third_party
for f in deps/*.repos; do vcs import src/third_party < "$f"; done
```

`all.repos` is a convenience list of the vendor files, and `tools/` can export an exact lock with
`vcs export --exact`. Entries are added when the autonomy and driver packages are brought in, after checking the version each one needs. Nothing is pinned yet.
