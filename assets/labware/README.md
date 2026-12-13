# Lab transport meshes

The lab transport demo loads these GLBs locally. The models use Y up and the
scene places them in a Z-up world. All six source models are released under
[CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/).

| File | Source | Use in the demo |
| --- | --- | --- |
| `rack.glb` | [Innerscene test tubes and rack](https://www.innerscene.com/tools/library/3d-parts/test-tubes-16-x-150-in-rack-1bc24ed8) | Six 16 × 150 mm glass tubes on 22 mm centres, at source scale. The moving water surfaces are drawn separately. |
| `bench.glb` | [Innerscene stainless bench](https://www.innerscene.com/tools/library/3d-parts/stainless-prep-table-1800-with-undershelf-and-splashback-1043dd70) | A 1.8 m bench with an undershelf and splashback. Depth is expanded to 0.91 m for the instruments and the worktop sits 0.87 m above the floor. |
| `centrifuge.glb` | [Innerscene centrifuge](https://www.innerscene.com/tools/library/3d-parts/centrifuge-99807ab5) | Bench instrument at source scale. Embedded textures were resized to at most 512 px per side for browser playback. |
| `spectrophotometer.glb` | [Mint spectrophotometer](https://mint.gg/free-3d-models/lab-spectrophotometer) | The source model is scaled uniformly to 0.33 m deep, with its feet on the bench. The robot drops the rack at a separate docking pad beside it. |
| `wash-bottle.glb` | [Innerscene wash bottle](https://www.innerscene.com/tools/library/3d-parts/wash-bottle-500-ml-b8053e04) | Bench accessory at source scale. |
| `beaker-100ml.glb` | [Innerscene low-form beakers](https://www.innerscene.com/tools/library/3d-parts/low-form-beakers-with-spout-50-to-1000-ml-44700b55) | The 100 mL beaker and its graduation mesh, centred for reuse as the source and receiver. |

The pipette and powered controller are original meshes built in the scene.
The graduated glass pipette is 435 mm long and the controller places its tip
515 mm from the robot flange. Its illustrated body and controls follow the
form of a powered pipette aid. [Sibata 20 mL graduated pipette](https://www.sibata.co.jp/wpcms/wp-content/themes/sibata/en/pdf/Measuring_Pipette%2C_CustomA%2C_Graduated_to_extreme_tip.pdf#page=1) · [PIPETBOY controller reference](https://assets.fishersci.com/TFS-Assets/CCG/EU/Integra-Biosciences/manuals/TEG003_EN%20PIPETBOY%20ACCU.pdf#page=6)

The rack starts with about 24.7 mL of water per open tube and 3.5 mm of
headspace. The free-surface approximation follows the first lateral mode of
a circular cylinder and estimates water lost once the rim is reached. The
mode frequency uses the tube radius and liquid depth. [NASA SP-8009, §4.2](https://ntrs.nasa.gov/api/citations/19690005221/downloads/19690005221.pdf#page=16)
