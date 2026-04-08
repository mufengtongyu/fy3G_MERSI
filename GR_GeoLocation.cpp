#include "GR_GeoLocation.h"


GR_GeoLocation::GR_GeoLocation()
{
	CalView();
}


//计算新网格的视轴
void GR_GeoLocation::CalView()
{
	double view_rot = 0.0;
	for (int i = 0; i < MERSI_GR_SAMPLE; i++)
	{
		view_rot = (-MERSI_GR_ANGLE + i*MERSI_GR_ANGLE * 2 / (MERSI_GR_SAMPLE - 1)) / 180 * PI;
		View[i][0] = 0;
		View[i][1] = -sin(view_rot);
		View[i][2] = cos(view_rot);
	}
}


/*********************************************************
计算采样点的辅助数据
const GRData &sdata						重组包后的缓存数据
GeoAuxData &geoauxdata					计算后的每个采样点的辅助数据
*********************************************************/
bool GR_GeoLocation::GetGeoAuxData(const GRData &sdata, GeoAuxData &geoauxdata)
{
	double GPSDataV[MERSI_GR_GEO_BUF][3], GPSDataP[MERSI_GR_GEO_BUF][3], GPSTime[MERSI_GR_GEO_BUF];

	for (int c = 0; c < MERSI_GR_GEO_BUF; c++)
	{
		//GPS数据
		GPSDataV[c][0] = (double)sdata.gpsdata[c].Vx;
		GPSDataV[c][1] = (double)sdata.gpsdata[c].Vy;
		GPSDataV[c][2] = (double)sdata.gpsdata[c].Vz;
		GPSDataP[c][0] = (double)sdata.gpsdata[c].Px;
		GPSDataP[c][1] = (double)sdata.gpsdata[c].Py;
		GPSDataP[c][2] = (double)sdata.gpsdata[c].Pz;
		GPSTime[c] = (double)sdata.gpsdata[c].Timetag;
	}

	//插值
	double darr[3];
	geoauxdata.Timetag = sdata.Timetag;

	if (!Linear_Interp(GPSDataV, GPSTime, geoauxdata.Timetag, MERSI_GR_GEO_BUF, darr))
		return false;

	geoauxdata.Vx = darr[0];
	geoauxdata.Vy = darr[1];
	geoauxdata.Vz = darr[2];

	if (!Linear_Interp(GPSDataP, GPSTime, geoauxdata.Timetag, MERSI_GR_GEO_BUF, darr))
		return false;

	geoauxdata.Px = darr[0];
	geoauxdata.Py = darr[1];
	geoauxdata.Pz = darr[2];

	return true;
}

//计算星下点经纬度（无卫星姿态）
void GR_GeoLocation::CalSateDownGeo(const GeoAuxData &geodata, GeoLonLat &geoLL)
{
	float T_orb_sc[9];						//T_orb_sc  卫星本体系至卫星轨道系的转换矩阵
	float T_ecr_orb[9];					//T_ecr_orb  卫星轨道系至J2000地心惯性系的转换矩阵
	float T_ecr_sc[9];
	float Tview[3] = { 0,0,1 };
	float vecr[3];
	float Att[3];
	float uori[9], pori[9];
	float targetTime = geodata.Timetag;

	pori[0] = geodata.Px;
	pori[1] = geodata.Py;
	pori[2] = geodata.Pz;
	vecr[0] = geodata.Vx;
	vecr[1] = geodata.Vy;
	vecr[2] = geodata.Vz;
	ecr2orb(targetTime, pori, vecr, T_ecr_orb);

	Att[0] = 0;
	Att[1] = 0;
	Att[2] = 0;
	orb2sc(Att, T_orb_sc);

	Matrix_Multi(T_ecr_orb, 3, 3, T_orb_sc, 3, 3, T_ecr_sc);
	Matrix_Multi(T_ecr_sc, 3, 3, Tview, 3, 1, uori);

	int j;
	double lon, lat;
	double tem, temu[3], temp[3];
	double temupdot, temu2, temp2;
	double x_ecef[3];

	double LONGA = 6378136.6;
	double sub_Esquare = 0.993305602004134;
	double SHORTB = 6356751.857971647;

	temp[0] = pori[0] / LONGA;
	temp[1] = pori[1] / LONGA;
	temp[2] = pori[2] / SHORTB;
	temp2 = temp[0] * temp[0] + temp[1] * temp[1] + temp[2] * temp[2] - 1.0;

	//所有的视轴x y z
	temu[0] = uori[0] / LONGA;
	temu[1] = uori[1] / LONGA;
	temu[2] = uori[2] / SHORTB;

	temu2 = temu[0] * temu[0] + temu[1] * temu[1] + temu[2] * temu[2];
	temupdot = temu[0] * temp[0] + temu[1] * temp[1] + temu[2] * temp[2];

	double a = temupdot*temupdot - temu2 * temp2;
	tem = (-temupdot - sqrt(a)) / temu2;

	x_ecef[0] = pori[0] + tem * uori[0];
	x_ecef[1] = pori[1] + tem * uori[1];
	x_ecef[2] = pori[2] + tem * uori[2];

	//坐标计算
	if (x_ecef[0] >= 0)
	{
		lon = (atan(x_ecef[1] / x_ecef[0]));
	}
	else if (x_ecef[1] >= 0)
	{
		lon = (atan(x_ecef[1] / x_ecef[0]) + PI);
	}
	else
	{
		lon = (atan(x_ecef[1] / x_ecef[0]) - PI);
	}
	lat = (atan(x_ecef[2] / sub_Esquare / sqrt(x_ecef[0] * x_ecef[0] + x_ecef[1] * x_ecef[1])));

	geoLL.lon = (short)(lon * 10000);
	geoLL.lat = (short)(lat * 10000);
}

void GR_GeoLocation::View2Coordinates(float *uori, float *pori, GeoLonLat &geoLL, GeoPoint &geo)
{
	double lon, lat;
	double tem, temu[3], temp[3];
	double temupdot, temu2, temp2;
	double x_ecef[3];

	double LONGA = 6378136.6;
	double FLAT = 1.0 / 298.25642;
	double ECCENTRICITY = sqrt(1 - (1 - FLAT)*(1 - FLAT));
	double SHORTB = LONGA*(1 - FLAT);

	//所有的视轴x y z
	temu[0] = uori[0] / LONGA;
	temu[1] = uori[1] / LONGA;
	temu[2] = uori[2] / SHORTB;

	temp[0] = pori[0] / LONGA;
	temp[1] = pori[1] / LONGA;
	temp[2] = pori[2] / SHORTB;

	temupdot = temu[0] * temp[0] + temu[1] * temp[1] + temu[2] * temp[2];
	temu2 = temu[0] * temu[0] + temu[1] * temu[1] + temu[2] * temu[2];
	temp2 = temp[0] * temp[0] + temp[1] * temp[1] + temp[2] * temp[2];

	double a = temupdot*temupdot - temu2 * (temp2 - 1.0);
	tem = (-temupdot - sqrt(a)) / temu2;

	x_ecef[0] = pori[0] + tem * uori[0];
	x_ecef[1] = pori[1] + tem * uori[1];
	x_ecef[2] = pori[2] + tem * uori[2];

	geo.x = x_ecef[0];
	geo.y = x_ecef[1];
	geo.z = x_ecef[2];

	//坐标计算
	if (x_ecef[0] >= 0)
	{
		lon = (atan(x_ecef[1] / x_ecef[0]));
	}
	else if (x_ecef[1] >= 0)
	{
		lon = (atan(x_ecef[1] / x_ecef[0]) + PI);
	}
	else
	{
		lon = (atan(x_ecef[1] / x_ecef[0]) - PI);
	}
	lat = (atan(x_ecef[2] / (1 - ECCENTRICITY*ECCENTRICITY) / sqrt(x_ecef[0] * x_ecef[0] + x_ecef[1] * x_ecef[1])));

	geo.lon = (short)(lon * 10000);
	geo.lat = (short)(lat * 10000);
	geoLL.lon = (short)(lon * 10000);
	geoLL.lat = (short)(lat * 10000);

}

/*********************************************************
坐标转换  本体到轨道，轨道到地心惯性，到地固
const GRData &sdata		解包的多周期数据
*********************************************************/
bool GR_GeoLocation::CalCoordinate(const GRData &sdata, GRPacketGeoData &Pack_GeoData, GridResampleGeoData &Resam_GeoData)
{
	//新网格单周期辅助数据
	GeoAuxData auxdata;

	//首先由解包后的辅助数据计算出采样点定位所需要的辅助数据
	if (!GetGeoAuxData(sdata, auxdata))
		return false;

	//计算转换矩阵相乘
	float T_ecr_orb[9], uori[3];
	float pecr[3] = { auxdata.Px, auxdata.Py, auxdata.Pz };
	float vecr[3] = { auxdata.Vx, auxdata.Vy, auxdata.Vz };

	ecr2orb(auxdata.Timetag, pecr, vecr, T_ecr_orb);

	//时间搬运
	Resam_GeoData.FirstPointTime = sdata.Timetag;
	//首点时间计算
	Pack_GeoData.FirstPointTime = timeformatexchange(sdata.Timetag);
	//首点经纬度
	CalSateDownGeo(auxdata, Pack_GeoData.FPGeo);

	Resam_GeoData.FPGeo = Pack_GeoData.FPGeo;

	for (int i = 0; i < MERSI_GR_SAMPLE; i++)
	{
		//计算坐标矩阵
		CalGeoMulti(T_ecr_orb, View[i], uori);

		//视轴转WGS坐标系下经纬度
		View2Coordinates(uori, pecr, Pack_GeoData.geo[i], Resam_GeoData.geo[i]);
	}

	return true;
}

