// SPDX-License-Identifier: GPL-2.0-or-later
#include "WorldMagneticModel.hpp"
#include <cmath>

extern "C"
{
#include <GeomagnetismHeader.h>
}

namespace
{
struct Coefficient
{
	double g, h, dg, dh;
};
#include "WmmCoefficients.inc"

constexpr int degree = 12;
constexpr int terms = CALCULATE_NUMTERMS(degree);
static_assert(sizeof(coefficients) / sizeof(Coefficient) == terms);

// NOAA uses one-based coefficient arrays owned by the caller.
struct Model
{
	double g[terms + 1]{}, h[terms + 1]{}, dg[terms + 1]{}, dh[terms + 1]{};
	MAGtype_MagneticModel data{};

	Model()
	{
		data.epoch = epoch;
		data.nMax = data.nMaxSecVar = degree;
		data.Main_Field_Coeff_G = g;
		data.Main_Field_Coeff_H = h;
		data.Secular_Var_Coeff_G = dg;
		data.Secular_Var_Coeff_H = dh;
	}
};
} // namespace

Pointing::MagneticField Pointing::magneticField(double latitude, double longitude, double altitude, double decimalYear)
{
	Model base, timed;
	for (int i = 1; i <= terms; ++i)
	{
		const auto& c = coefficients[i - 1];
		base.g[i] = c.g;
		base.h[i] = c.h;
		base.dg[i] = c.dg;
		base.dh[i] = c.dh;
	}
	MAGtype_Date date{};
	date.DecimalYear = decimalYear;
	MAG_TimelyModifyMagneticModel(date, &base.data, &timed.data);

	MAGtype_Ellipsoid ellipsoid{};
	MAGtype_Geoid geoid{};
	MAG_SetDefaults(&ellipsoid, &geoid);
	MAGtype_CoordGeodetic location{};
	location.phi = latitude;
	location.lambda = longitude;
	location.HeightAboveEllipsoid = altitude / 1000.;
	MAGtype_CoordSpherical spherical{};
	MAG_GeodeticToSpherical(ellipsoid, location, &spherical);
	MAGtype_GeoMagneticElements field{};
	MAG_Geomag(ellipsoid, spherical, location, &timed.data, &field);

	constexpr double rad = 0.017453292519943295;
	return {field.Decl * rad, field.Incl * rad, field.F * 0.001};
}
