# World Magnetic Model 2025

[NOAA NCEI standard WMM C release](https://www.ncei.noaa.gov/products/world-magnetic-model/software-coefficients-linux)
([source archive](https://www.ngdc.noaa.gov/geomag/WMM/data/WMM2025/wmm2025_Linux.zip)).

Archive SHA-256
`e3a0fb9c9275f72574200456da20c3e7408dd7fa54e48abf3c4a0681b1ed3c2b`

The upstream files under wmm2025_Linux/src used here are GeomagnetismLibrary.c
and GeomagnetismHeader.h. The NOAA source code is U.S. Government material in
the public domain and is not subject to copyright protection. See the notice
in GeomagnetismLibrary.c.

WMM2025.COF comes from the [NOAA coefficient archive](https://www.ncei.noaa.gov/sites/default/files/2024-12/WMM2025COF.zip).
It matches data/WMM.COF in the Linux release except for header whitespace.
Model credit goes to NOAA NCEI and the British Geological Survey
([DOI](https://doi.org/10.25921/aqfd-sd83)).

Pointing embeds the coefficients at build time and supplies WGS84 ellipsoid
heights directly. The command-line programs and EGM96 grid are omitted.
For the next model release, update the coefficient path in
src/core/pointing/CMakeLists.txt and the official reference cases in
src/tests together, then run testPointing.
