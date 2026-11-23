# Security

Do not commit credentials, Wi-Fi passwords, tokens or keys. `gitleaks` runs in pre-commit and CI.
If a secret is committed, rotate it first, then tell the maintainers. Removing it from git history
does not make it safe again.
