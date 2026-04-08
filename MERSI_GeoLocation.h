#pragma once
#include "GeoFunction.h"


class MERSI_GeoLocation
{
private:
	/*定标类型标识*/
	bool VISflag;
	bool excalibflag;//外部定标
	/*可见光定标查找表*/
	float Calib_Table[20][MERSI_MAXDN];    //A面（10元）+ B面（10元）
	/*红外定标系数*/
	Calibratedata_IR IR_Calipara;
	/*定位安装矩阵、视轴*/
	float T_sc_inst[9];
	float view[2][MERSI_BORESIGHT * 3];
	/*第1个曝光点对应的角度（弧度）*/
	float angle1;
	/*相邻两次曝光之间扫描镜转过的角度（弧度）*/
	float angle2;
	/*相邻两次曝光之间时间间隔（ms）*/
	float gaptime;
	/*时间间隔、姿态矩阵*/
	float xiHuaShiJian[MERSI_SAMPLE];
	float Tx[MERSI_SAMPLE][9];
	/*是否计算高程*/
	bool demflag;

public:
	//--------------------------------------------------每周期定位定标的函数
	void Initial(const MERSIUpload &mersiupload, const int chnum);//参数初始化
	//void Initial_excalibflag(const bool excalibflag);//参数初始化_外部定标
	//void Initial_t_sc_init(const float t_sc_init[]);//参数初始化_安装矩阵
	//void Initial_angle(const float angle[][]);//参数初始化_安装矩阵
	void RadioCalibration(const MERSIData &sdata, GeoXYZPoint geoXY[][1560], GeoLonLatPoint geoLL[][1560]);
	bool CalCoordinate(const MERSIData &sdata, PayloadResampleGeoData &Resam_GeoData, LocationPacketGeoData &Pack_GeoData); //定位定标调度
	bool GetGeoAuxData(const MERSIData &sdata, GeoAuxData geoauxdata[]);//插值计算
	void CalSateDownGeo(const GeoAuxData &geodata, GeoLonLat &geoLL);//计算星下点经纬度
	void CalGeoMatrix(const float T_sc_inst[], const float Tx[], const GeoAuxData &geodata, const float Tview[], float uori[], float pori[]);//转换矩阵 视轴 到地球
	void View2Coordinates(int i, float *uori, float *pori, GeoXYZPoint geoXY[][1560], GeoLonLatPoint geoLL[][1560]);//计算xyz, 经纬度
};




