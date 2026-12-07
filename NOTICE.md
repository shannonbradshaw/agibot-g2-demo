# Licenses and attribution

| Material | License | Where |
| --- | --- | --- |
| Code, tests, build files and prose written for this repository | MIT ([LICENSE](LICENSE)) | everything not named in the next row |
| Joint names and limits read out of AgiBot's G2 robot files, and images of the simulated G2 | Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International ([LICENSES/CC-BY-NC-SA-4.0.txt](LICENSES/CC-BY-NC-SA-4.0.txt)) | `motiondemo/data/g2_crsb_omnipicker.limits.json`; everything under `evidence/live/` (the camera images, and the command output, which repeats the joint limits: `cmd-limits.json` holds all 44 values); and the module archive, which embeds the limits file |

This repository holds no AgiBot robot files (no USD, URDF or meshes).

## AgiBot G2 data (CC BY-NC-SA 4.0)

- Author: AgiBot (the `agibot-world` organization on Hugging Face).
- Source: the `GenieSimAssets` dataset, <https://huggingface.co/datasets/agibot-world/GenieSimAssets>, folder `robot/G2_crsB_omnipicker`, at commit `34e5a838eaf4a1fa69d947c395bc8f44bc0cda56`.
- License: <https://creativecommons.org/licenses/by-nc-sa/4.0/>.
- What was changed: `scripts/build_limits.py` copied the names and limits of the 22 torso, head and arm joints from the model listing in [shannonbradshaw/agibot-g2-sim](https://github.com/shannonbradshaw/agibot-g2-sim) (`g2sim/data/g2_crsb_omnipicker.model.json`), which a script there read out of AgiBot's USD.
- The images under `evidence/live/` are Isaac Sim renders of AgiBot's G2 model.

The license requires credit to AgiBot, no commercial use, and the same license on anything made from these files.
