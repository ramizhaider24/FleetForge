| robots | baseline wall ms | rerun of baseline | + flat hash sets | + incremental replan | speedup vs baseline (total) | completed/released (baseline → incremental) | collisions | peak RSS MB (incremental) |
|---|---|---|---|---|---|---|---|---|
| 1 | 3 | 3 | 2 | 2 | 1.4x | 9/11 → 9/11 | 0 | 1 |
| 5 | 39 | 48 | 24 | 17 | 2.3x | 42/52 → 43/52 | 0 | 1 |
| 10 | 160 | 174 | 80 | 44 | 3.7x | 84/94 → 85/94 | 0 | 1 |
| 25 | 3020 | 3087 | 1355 | 169 | 17.9x | 147/248 → 186/248 | 0 | 2 |
| 50 | 35671 | 35042 | 16464 | 385 | 92.6x | 179/517 → 183/517 | 0 | 2 |
| 100 | n/a | n/a | n/a | 1116 | n/a | n/a → 149/517 | 0 | 3 |
