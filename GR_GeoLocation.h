#pragma once
#include "GeoFunction.h"


class GR_GeoLocation
{
private:
	//----------------------------------------------------需要计算一次的数据
	float View[MERSI_GR_SAMPLE][3];						//新网格视轴数据

public:
	//----------------------------------------------------每周期定位定标的函数
	GR_GeoLocation();

	void CalView();
	bool GetGeoAuxData(const GRData &sdata, GeoAuxData &geoauxdata);
	void CalSateDownGeo(const GeoAuxData &geodata, GeoLonLat &geoLL);
	void View2Coordinates(float *uori, float *pori, GeoLonLat &geoLL, GeoPoint &geo);
	bool CalCoordinate(const GRData &sdata, GRPacketGeoData &Pack_GeoData, GridResampleGeoData &Resam_GeoData);
};

