# Setup, identity and SSH

Settings and keys belong to the person: change them when asked. `--global` applies to every repository of that
user, and the default applies to this clone.

## Identity and settings

| When | Command | Level | Check after |
|---|---|---|---|
| see settings and where each comes from | `git config --list --show-origin` | read | |
| see who commits here | `git config user.name`, `git config user.email` | read | |
| set the name everywhere | `git config --global user.name "<name>"` | local | `git config user.name` |
| set the email everywhere | `git config --global user.email <email>` | local | `git config user.email` |
| set the email for this clone | `git config user.email <email>` | local | `git config --show-origin user.email` |
| choose the editor | `git config --global core.editor "code --wait"` | local | `git var GIT_EDITOR` |
| drop deleted remote branches on fetch | `git config --global fetch.prune true` | local | `git config fetch.prune` |
| remove a setting | `git config --unset <key>` | local | `git config <key>` prints nothing |
| enable LFS for this user | `git lfs install` | local | `git lfs env` |

Use an email that the GitHub account lists, so commits link to the person. GitHub's private `noreply` address is
shown under Settings, Emails.

## SSH keys

The person runs the key and agent commands in their own terminal, because they ask for a passphrase. The private
key file stays on their machine: share only the `.pub` file.

| When | Command | Level | Check after |
|---|---|---|---|
| look for a key | `ls ~/.ssh` | read | |
| make a key | `ssh-keygen -t ed25519 -C "<email>"` | local | `ls ~/.ssh` |
| load it, Linux or Git Bash | `eval "$(ssh-agent -s)"`, then `ssh-add ~/.ssh/id_ed25519` | local | `ssh-add -l` |
| show the public half | `cat ~/.ssh/id_ed25519.pub` | read | |
| test the login | `ssh -T git@github.com` | read | greets the account by login |

Paste the public key at GitHub, Settings, SSH and GPG keys. Accept GitHub's host key only when it matches the
[published fingerprints](https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/githubs-ssh-key-fingerprints).

For the Windows agent, run once in an administrator PowerShell, then add the key:

```powershell
Get-Service ssh-agent | Set-Service -StartupType Automatic
Start-Service ssh-agent
ssh-add $env:USERPROFILE\.ssh\id_ed25519
```

Git for Windows ships its own `ssh`. To make git use the Windows agent:
`git config --global core.sshCommand C:/Windows/System32/OpenSSH/ssh.exe`.

## Several accounts

1. Make one key per account: `ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_team`.
2. Give each a host alias in `~/.ssh/config`:

   ```
   Host github-team
       HostName github.com
       User git
       IdentityFile ~/.ssh/id_ed25519_team
       IdentitiesOnly yes
   ```

3. Point the clone at the alias: `git remote set-url origin git@github-team:iitbmartian/rover_2027.git`
4. Set that account's email in the clone: `git config user.email <email>`.
5. Check: `ssh -T git@github-team`, `git remote -v`, `git config user.email`.

To pick the identity by folder, add this to `~/.gitconfig` and put the email in the named file:

```
[includeIf "gitdir/i:E:/team/"]
    path = ~/.gitconfig-team
```

`gh` keeps its own logins: `gh auth status` lists them and `gh auth switch` changes the active one.
