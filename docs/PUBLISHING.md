# Publishing checklist (nothing has been published)

The repository is **local only**. Nothing has been pushed, no remote exists, no GitHub Pages site is live. To publish, you must decide and do it yourself:
1. Review `NOTICE` and the AI-assisted-development disclosure in README; keep it.
2. Re-run `./ff test`, `./ff pytest`, `./ff web-test`, `./ff e2e`, `./ff ros2` and refresh `results/`.
3. Create the GitHub repo yourself and push: `git remote add origin <url> && git push -u origin master` (nothing here does this).
4. Enable Pages from `docs/showcase/` only if you accept that it shows **recorded** data (the page says so).
5. Replace any claim in RESUME_EVIDENCE.md you cannot defend in an interview; every line there maps to a file and command.
