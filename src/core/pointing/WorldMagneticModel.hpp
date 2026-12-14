// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

namespace Pointing
{
struct MagneticField
{
	double declination; // radians east of true north
	double inclination; // radians down from horizontal
	double strength;    // microtesla, as reported by Android
};

//! Geodetic latitude and east longitude in degrees, WGS84 height in metres.
MagneticField magneticField(double latitude, double longitude, double altitude, double decimalYear);
} // namespace Pointing
