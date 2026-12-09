# RoboMaster consolidation

Four public source repositories were consolidated into phase folders. Every imported file tree matches its source default branch exactly, and all four source tips are ancestors of the combined main branch. Source commit histories were imported without squashing.

| Source repository | Destination | Imported commit |
| --- | --- | --- |
| [ROBOMASTRE-odometry-Error-Phase-3](https://github.com/faisalzahid14/ROBOMASTRE-odometry-Error-Phase-3) | `Phase-3` | `bc84fef13344ba56697af672d742b965a851446c` |
| [RoboMaster_Phase4](https://github.com/faisalzahid14/RoboMaster_Phase4) | `Phase-4` | `2dad6f5d6dad624240b7423dfc8eace3deb35536` |
| [PHASE-5](https://github.com/faisalzahid14/PHASE-5) | `Phase-5/Bearing-Mapping` | `2adf5bd2d1057404033f96ec2a03a1a745eccfe8` |
| [SCE672-Phase5-Three-Tag-Mapping](https://github.com/faisalzahid14/SCE672-Phase5-Three-Tag-Mapping) | `Phase-5/Three-Tag-Mapping` | `6b1696c5cb19b19be69fda96abb1b4dc5bfa6b0f` |

The root GitHub Actions workflow validates both Phase 5 versions from their new folders. Historical workflows remain inside the imported folders for provenance.

Validation: 32 Phase 4 unit tests passed; 9 estimator tests passed in each Phase 5 version. Exact Git tree comparisons passed for all four imports.

The original repositories retain their existing history and URLs; their descriptions and homepage links direct readers to this repository. Archiving remains pending because automatic approval review blocked that action. Issues, pull requests, releases, and repository settings are not migrated.
