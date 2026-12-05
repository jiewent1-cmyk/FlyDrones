# Third-party data and software

## Connectome data (not included in this repository)

**MaleCNS v1.0** - HHMI Janelia FlyEM, University of Cambridge (Department of Zoology), MRC Laboratory of
Molecular Biology, Google Research. Licensed under **CC-BY 4.0**. Project page: https://male-cns.janelia.org/
MiniFly (`src/flydrones/brain/synthetic.py`, `ecps295/my_minifly.py`) is a small hand-wired network that uses MaleCNS
cell-type names; the full-connectome loader is kept in `src/flydrones/brain/connectome.py`.

If you publish results, videos or derived data, credit the MaleCNS authors and cite their paper.

## Model parameters

LIF neuron parameters follow Shiu P.K. et al., *Nature* 2024, and their open code
(https://github.com/philshiu/Drosophila_brain_model). No code was copied; parameters are cited.

## Ground console web view

`ecps295/deploy/console/mac/web/vendor/` contains three.js and its OrbitControls (MIT) and Leaflet (BSD-2-Clause, see
`vendor/leaflet/LICENSE`).

## Upstream code

`src/flydrones/` and `tests/` come from [FlyDrones](https://github.com/SpikeCalls/FlyDrones) by SpikeCalls (MIT, see
`LICENSE`).

## Optional dependencies

Installed separately by pip, each under its own licence: numpy, scipy, PyYAML, matplotlib, Pillow,
OpenCV, MediaPipe (Apache-2.0; the hand landmark model is downloaded from Google on first use),
pymavlink.
