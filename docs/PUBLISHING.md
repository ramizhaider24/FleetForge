# Publishing checklist (nothing has been published, pushed, deployed or created remotely)

State: local git repository only (branch `master`), no remote. The owner decides if/when to publish.

Before publishing:
1. Set the commit author you want public: existing commits use a local-hostname email. If that is unwanted, rewrite history (`git filter-branch --env-filter` / `git filter-repo --mailmap`) before the first push.
2. Re-run `./ff test`, `./ff pytest`, `./ff web-test`, `./ff e2e`, `./ff ros2`; refresh `results/` if numbers changed.
3. Keep the AI-assisted-development disclosure (README, NOTICE, showcase page). LICENSE is MIT for original code; THIRD_PARTY_NOTICES.md lists dependencies.
4. Create the GitHub repository yourself, then `git remote add origin <url> && git push -u origin master`.
5. GitHub Pages: set source to branch `master`, folder `/docs`. `docs/index.html` redirects to `docs/showcase/` (self-contained: recorded replay, screenshots, 40 s demo video, benchmark tables; everything is labelled as recorded).
6. After pushing, GitHub Actions will run `.github/workflows/ci.yml` for the first time. Expect to fix first-run issues; do not advertise a CI badge until it is green.
7. Portfolio site: FleetForge entry added locally in the portfolio repository (not deployed). Update the GitHub/demo links there after publication.
