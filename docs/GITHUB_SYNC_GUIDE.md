# GitHub Repository Sync & Submodule Guide (`roniejosephv-star`)

Your GitHub CLI is connected as **`roniejosephv-star`** (`repo, read:org, gist, workflow` scopes). Currently `staride-so101-testbed` has **no git remote** configured — nothing has been created or pushed automatically.

When you are ready to publish (choose **private** or **public** repo name, e.g. `roniejosephv-star/staride-so101-testbed`):

## 1. Convert Embedded `third_party/*` Repos to Proper Git Submodules
*(So fresh `git clone --recurse-submodules` pulls exact pinned commits matching `third_party/LOCK.md`!)*
```powershell
Set-Location r:\Star_Ride\staride-so101-testbed
git rm --cached third_party/so101-sim2real third_party/SMASHe
git submodule add https://github.com/Aron0709/so101-sim2real.git third_party/so101-sim2real
git -C third_party/so101-sim2real checkout 86c646eb6f28f59ea7b9bc5b09c69f0f3f47eb61
git submodule add https://github.com/ashBabu/SMASHe.git third_party/SMASHe
git -C third_party/SMASHe checkout 7efc4631a7c283201de74b3b252da44201d5987f
git add .gitmodules third_party
git commit -m "Convert pinned third_party repos to git submodules"
```

## 2. Create Repo & Push `master`
```powershell
gh repo create roniejosephv-star/staride-so101-testbed --private --source=. --remote=origin --push
```

## 3. Mirror `G0`–`G10` Gates to GitHub Issues
```powershell
# Creates one closed (completed) issue per gate from docs/TASK_GATES.md
# Ask Antigravity "sync G0-G10 to GitHub" once origin exists and it will run this automatically!
```
