/*
* MERSI_GeoLocation.cpp
*
*  Created on : 2022年10月12日
* Author : Administrator
*/
#include "MERSI_GeoLocation.h"

//参数初始化
void MERSI_GeoLocation::Initial(const MERSIUpload &mersiupload, const int chnum)
{
	//是否高程
	demflag = mersiupload.demflag;
	//外部定标
	excalibflag = mersiupload.excalibflag;

	//定标
	if (chnum < 3)//可见光
	{
		VISflag = 1;
		for (int i = 0; i < 2; i++)//AB面
		{
			for (int j = 0; j < MERSI_BORESIGHT; j++)//10元
			{
				for (int c = 0; c < MERSI_MAXDN; c++)//4096
				{
					Calib_Table[i * MERSI_BORESIGHT + j][c] = mersiupload.vis_cb[chnum].c_si[i][j][0] *c + mersiupload.vis_cb[chnum].c_si[i][j][1]+0.01;
				}
			}
		}
	}
	else//红外
	{
		VISflag = 0;
		memcpy(IR_Calipara.c_dij, mersiupload.ir_cb[chnum-5].c_dij, sizeof(float) * 5 * 2 * 3);
		memcpy(IR_Calipara.c_Vc, mersiupload.ir_cb[chnum - 5].c_Vc, sizeof(float) * 2 * 10);
		memcpy(IR_Calipara.c_a0a2, mersiupload.ir_cb[chnum - 5].c_a0a2, sizeof(float) * 2 * 10 * 2);
		memcpy(IR_Calipara.c_A, mersiupload.ir_cb[chnum - 5].c_A, sizeof(float) * 2 * 10 * 2);
	}
	
	//安装矩阵初始化	
	memcpy(T_sc_inst, mersiupload.T_sc_inst, sizeof(float) * 9);

	//视轴（归一化之后的值）
	memcpy(view, mersiupload.view_para[chnum].c_view, sizeof(float) *2* MERSI_BORESIGHT * 3);//view格式 [2][3][10]

	//第1个曝光点对应的角度（弧度）
	angle1 = mersiupload.angle[chnum][0];

	//相邻两次曝光之间扫描镜转过的角度（弧度）
	angle2 = (mersiupload.angle[chnum][1]- angle1)/1559;

	//相邻两次曝光之间时间间隔（ms）
	gaptime = (mersiupload.angle[chnum][1] - angle1) / 1559/PI*2/3*1000;

	double view_rot;

	for (int i = 0; i < MERSI_SAMPLE; i++)
	{
		view_rot = angle1 + i*angle2;
		getTx(view_rot, Tx[i]);
		xiHuaShiJian[i] = i*gaptime;
	}

	return;
}

//计算可见光、红外定标
void MERSI_GeoLocation::RadioCalibration(const MERSIData &sdata, GeoXYZPoint geoXY[][1560], GeoLonLatPoint geoLL[][1560])
{
	double dn = 0;
	ushort udn = 0;
	if (VISflag == 0)//（计算Tr a1 Cc）
	{
		double Tr = 0;
		double a0,a1,a2;
		double Cb[MERSI_BORESIGHT] = { 0 };
		double Cc[MERSI_BORESIGHT] = { 0 };
		double N = 0;
		double Ne = 0;
		for (int i = 0; i < 5; i++)
		{
			Tr += IR_Calipara.c_dij[i][sdata.camdata.ABflag][0] + IR_Calipara.c_dij[i][sdata.camdata.ABflag][1] * sdata.camdata.Black_tem[i] + IR_Calipara.c_dij[i][sdata.camdata.ABflag][2] * sdata.camdata.Black_tem[i] * sdata.camdata.Black_tem[i];
		}
		Tr = Tr / 5;

		for (int i = 0; i < MERSI_BORESIGHT; i++)
		{
			N = C1*pow(IR_Calipara.c_Vc[sdata.camdata.ABflag][i], 3) / (exp(C2*IR_Calipara.c_Vc[sdata.camdata.ABflag][i] / Tr) - 1);
			for (int j = 0; j < 20; j++)
			{
				Cc[i] += sdata.camdata.Cold_ch[i * 20 + j];
			}
			Cc[i] /= 20.0;
			for (int j = 0; j < 10; j++)
			{
				Cb[i] += sdata.camdata.Black_ch[i * 10 + j];
			}
			Cb[i] /= 10.0;

			if (excalibflag == 1)
			{
				a0 = IR_Calipara.c_a0a2[sdata.camdata.ABflag][i][0];
				a1 = IR_Calipara.c_a0a2[sdata.camdata.ABflag][i][1];
				a2 = 0;
			}
			else 
			{
				a0 = IR_Calipara.c_a0a2[sdata.camdata.ABflag][i][0];
				a1 = (N - IR_Calipara.c_a0a2[sdata.camdata.ABflag][i][0] - IR_Calipara.c_a0a2[sdata.camdata.ABflag][i][1] * (Cb[i] - Cc[i])*(Cb[i] - Cc[i])) / (Cb[i] - Cc[i]);
				a2 = IR_Calipara.c_a0a2[sdata.camdata.ABflag][i][1];
			}
			
			for (int j = 0; j < MERSI_SAMPLE; j++)
			{
				Ne = a0 + a1 * (sdata.camdata.Camera_ch[j + i*MERSI_SAMPLE] - Cc[i]) + a2 * (sdata.camdata.Camera_ch[j + i*MERSI_SAMPLE] - Cc[i]) * (sdata.camdata.Camera_ch[j + i*MERSI_SAMPLE] - Cc[i]);
				dn = IR_Calipara.c_A[sdata.camdata.ABflag][i][0] *(C2*IR_Calipara.c_Vc[sdata.camdata.ABflag][i] / log(1 + C1*IR_Calipara.c_Vc[sdata.camdata.ABflag][i] * IR_Calipara.c_Vc[sdata.camdata.ABflag][i] * IR_Calipara.c_Vc[sdata.camdata.ABflag][i] / Ne)) + IR_Calipara.c_A[sdata.camdata.ABflag][i][1];
				geoLL[i][j].dn = dn;
				geoXY[i][j].dn = dn;
			}
		}

	}
	else
	{
		for (int i = 0; i < MERSI_BORESIGHT; i++)
		{
			for (int j = 0; j < MERSI_SAMPLE; j++)
			{
				udn = sdata.camdata.Camera_ch[j + i*MERSI_SAMPLE];
				dn = Calib_Table[sdata.camdata.ABflag*MERSI_BORESIGHT + i][udn];
				geoLL[i][j].dn = dn;
				geoXY[i][j].dn = dn;
			}
		}
	}
}

/*********************************************************
计算每个采样点的辅助数据
const MERSI_calData &sdata						重组包后的缓存数据
GeoAuxData geoauxdata[MERSI_SAMPLE]		    每个采样点的辅助数据
*********************************************************/
bool MERSI_GeoLocation::GetGeoAuxData(const MERSIData &sdata, GeoAuxData geoauxdata[])
{
	double AttData[MERSI_GEO_BUF][3], AttTime[MERSI_GEO_BUF];
	double GPSDataV[MERSI_GEO_BUF][3], GPSDataP[MERSI_GEO_BUF][3], GPSTime[MERSI_GEO_BUF];

	for (int c = 0; c < MERSI_GEO_BUF; c++)
	{
		//姿态数据
		AttData[c][0] = (double)sdata.attdata[c].Phi;
		AttData[c][1] = (double)sdata.attdata[c].Theta;
		AttData[c][2] = (double)sdata.attdata[c].Psi;
		AttTime[c] = (double)sdata.attdata[c].Timetag;

		//GPS数据
		GPSDataV[c][0] = (double)sdata.gpsdata[c].Vx;
		GPSDataV[c][1] = (double)sdata.gpsdata[c].Vy;
		GPSDataV[c][2] = (double)sdata.gpsdata[c].Vz;
		GPSDataP[c][0] = (double)sdata.gpsdata[c].Px;
		GPSDataP[c][1] = (double)sdata.gpsdata[c].Py;
		GPSDataP[c][2] = (double)sdata.gpsdata[c].Pz;
		GPSTime[c] = (double)sdata.gpsdata[c].Timetag;
	}

	//对该周期的所有采样点时刻进行定位辅助数据插值，包含GPS,轨道，姿态数据
	double darr[3];
	double duse = sdata.camdata.FirstPointTimetag;//首个采样点时刻

	for (int i = 0; i < MERSI_SAMPLE; i++)
	{
		geoauxdata[i].Timetag = duse + xiHuaShiJian[i];		//每个采样点的曝光时间

		if (!Linear_Interp(AttData, AttTime, geoauxdata[i].Timetag, MERSI_GEO_BUF, darr))
			return false;

		geoauxdata[i].Phi = darr[0];
		geoauxdata[i].Theta = darr[1];
		geoauxdata[i].Psi = darr[2];

		if (!Linear_Interp(GPSDataV, GPSTime, geoauxdata[i].Timetag, MERSI_GEO_BUF, darr))
			return false;

		geoauxdata[i].Vx = darr[0];
		geoauxdata[i].Vy = darr[1];
		geoauxdata[i].Vz = darr[2];

		if (!Linear_Interp(GPSDataP, GPSTime, geoauxdata[i].Timetag, MERSI_GEO_BUF, darr))
			return false;

		geoauxdata[i].Px = darr[0];
		geoauxdata[i].Py = darr[1];
		geoauxdata[i].Pz = darr[2];
	}

	return true;
}

//计算星下点经纬度（无卫星姿态）
void MERSI_GeoLocation::CalSateDownGeo(const GeoAuxData &geodata, GeoLonLat &geoLL)
{
	float T_orb_sc[9];						//T_orb_sc  卫星本体系至卫星轨道系的转换矩阵
	float T_ecr_orb[9];					//T_ecr_orb  卫星轨道系至J2000地心惯性系的转换矩阵
	float T_ecr_sc[9];
	float Tview[3] = { 0,0,1 };
	float vecr[3];
	float Att[3];
	float uori[9], pori[9];
	double targetTime = geodata.Timetag;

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

//计算旋转矩阵相乘的结果 从84到载荷本体
void MERSI_GeoLocation::CalGeoMatrix(const float T_sc_inst[], const float Tx[], const GeoAuxData &geodata, const float Tview[], float uori[], float pori[])
{
	float T_ecr_sc[9];
	float T_orb_sc[9];						//T_orb_sc  卫星本体系至卫星轨道系的转换矩阵
	float T_ecr_orb[9];					//T_ecr_orb  卫星轨道系至J2000地心惯性系的转换矩阵
	float T_ecr_x[9];
	float T_ecr_inst[9];

	float vecr[3];
	float Att[3];

	double targetTime = geodata.Timetag;

	pori[0] = geodata.Px;
	pori[1] = geodata.Py;
	pori[2] = geodata.Pz;
	vecr[0] = geodata.Vx;
	vecr[1] = geodata.Vy;
	vecr[2] = geodata.Vz;
	ecr2orb(targetTime, pori, vecr, T_ecr_orb);

	Att[0] = geodata.Psi;
	Att[1] = geodata.Phi;
	Att[2] = geodata.Theta;
	orb2sc(Att, T_orb_sc);

	Matrix_Multi(T_ecr_orb, 3, 3, T_orb_sc, 3, 3, T_ecr_sc);
	Matrix_Multi(T_ecr_sc, 3, 3, Tx, 3, 3, T_ecr_x);
	Matrix_Multi(T_ecr_x, 3, 3, T_sc_inst, 3, 3, T_ecr_inst);
	Matrix_Multi(T_ecr_inst, 3, 3, Tview, 3, MERSI_BORESIGHT, uori);
}

//视轴转WGS坐标系下经纬度
void MERSI_GeoLocation::View2Coordinates(int j, float *uori, float *pori, GeoXYZPoint geoXY[][1560], GeoLonLatPoint geoLL[][1560])
{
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
	for (int i = 0; i < MERSI_BORESIGHT; i++)
	{
		int index2 = MERSI_BORESIGHT + i;
		int index3 = MERSI_BORESIGHT * 2 + i;
		temu[0] = uori[i] / LONGA;
		temu[1] = uori[index2] / LONGA;
		temu[2] = uori[index3] / SHORTB;

		temu2 = temu[0] * temu[0] + temu[1] * temu[1] + temu[2] * temu[2];
		temupdot = temu[0] * temp[0] + temu[1] * temp[1] + temu[2] * temp[2];

		double a = temupdot*temupdot - temu2 * temp2;
		tem = (-temupdot - sqrt(a)) / temu2;

		x_ecef[0] = pori[0] + tem * uori[i];
		x_ecef[1] = pori[1] + tem * uori[index2];
		x_ecef[2] = pori[2] + tem * uori[index3];

		geoXY[i][j].x = x_ecef[0];
		geoXY[i][j].y = x_ecef[1];
		geoXY[i][j].z = x_ecef[2];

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

		geoLL[i][j].lon = (short)(lon * 10000);
		geoLL[i][j].lat = (short)(lat * 10000);
	}
}

/*********************************************************
坐标转换  本体到轨道，轨道到地心惯性，到地固
输入解包后的载荷和辅助数据，输出定位数据，分为下传的和作为重采样输出的
*********************************************************/
bool MERSI_GeoLocation::CalCoordinate(const MERSIData &sdata, PayloadResampleGeoData &Resam_GeoData, LocationPacketGeoData &Pack_GeoData)
{
	//定位插值
	GeoAuxData auxdata[MERSI_SAMPLE];
	//首先由解包后的辅助数据计算出采样点定位所需要的辅助数据
	if (!GetGeoAuxData(sdata, auxdata))
		return false;

	//计算四个转换矩阵相乘结果
	float uori[MERSI_BORESIGHT * 3], pori[3];

	//广播时间码
	Pack_GeoData.Timetag = timeformatexchange(sdata.camdata.Timetag);
	//首点星下点计算
	Pack_GeoData.FirstPointTime = timeformatexchange(sdata.camdata.FirstPointTimetag);
	//首点经纬度
	CalSateDownGeo(auxdata[0], Pack_GeoData.FPGeo);
	
	//定标算法
	RadioCalibration(sdata, Resam_GeoData.geo, Pack_GeoData.geo);

	for (int j = 0; j < MERSI_SAMPLE; j++)
	{
		//定位算法-矩阵转换
		CalGeoMatrix(T_sc_inst, Tx[j], auxdata[j], view[sdata.camdata.ABflag], uori, pori);

		//视轴转WGS坐标系下经纬度
		View2Coordinates(j, uori, pori, Resam_GeoData.geo, Pack_GeoData.geo);
	}

	return true;
}

