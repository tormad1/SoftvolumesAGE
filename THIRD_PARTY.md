# Third-party code

SoftVolume uses the Eigen 3.4.0 headers from [the Eigen repository](https://gitlab.com/libeigen/eigen/-/tree/3.4.0), commit `3147391d946bb4b6c68edd901f2add6ac1f31f8c`. The unmodified Eigen directory and upstream COPYING files are bundled under `third_party/eigen` in the source archive. In the SDK they are under `include/softvolume/vendor` and `licenses/eigen`. SoftVolume compiles its solver with `EIGEN_MPL2_ONLY`.

The small runtime archive includes the license texts under `licenses/eigen`. The corresponding header sources are in the source archive, SDK and linked upstream commit.

See Eigen's COPYING.README and accompanying license texts for the terms covering the third-party headers. These files do not grant rights to the SoftVolume code. The toolkit includes no sandbox, third-party anatomy models, or scene data.

Offline packages generated with `pack.ps1` stay outside the repository tree under `%LOCALAPPDATA%\SoftVolume\dist`.
