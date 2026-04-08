#include "MERSI_Receive.h"

/*-------------------上注函数------------------*/

//注数模块用作测试
void MERSIParaLoad(MERSIUpload &MERSI_ParaUpLoad)
{
	//是否高程
	MERSI_ParaUpLoad.demflag = true;
	//全球拼图升降轨
	MERSI_ParaUpLoad.qqptlift = 3; //1为升轨 2为降轨 3为混合

	//安装矩阵初始化
	float dinst[9] =
	{
		1, 0, 0,
		0, 1, 0,
		0, 0, 1
	};
	memcpy(MERSI_ParaUpLoad.T_sc_inst, dinst, sizeof(float) * 9);

	//视轴系数
	VIEW_PARA view_para[MERSI_CH_ALL];
	float temp[MERSI_BORESIGHT];
	int i, j, c, k;
	double IFOV = 0.5 / 410;
	for (k = 0; k < 2; k++)
	{
		for (i = 0; i < MERSI_CH_ALL; i++)
		{
			for (j = 0; j < MERSI_BORESIGHT; j++)
			{
				view_para[i].c_view[k][0][j] = (-4.5 + j * 1) * IFOV;
				view_para[i].c_view[k][1][j] = 0;
				view_para[i].c_view[k][2][j] = 1;
				temp[j] = sqrt(pow(view_para[i].c_view[k][0][j], 2) + pow(view_para[i].c_view[k][1][j], 2) + pow(view_para[i].c_view[k][2][j], 2));
				for (c = 0; c < 3; c++)
				{
					view_para[i].c_view[k][c][j] /= temp[j];
				}
			}
		}
	}
	memcpy(MERSI_ParaUpLoad.view_para, view_para, sizeof(VIEW_PARA)* (MERSI_CH_ALL));

	//采样点角度
	for (int i = 0; i < MERSI_CH_ALL; i++)
	{
		MERSI_ParaUpLoad.angle[i][0] = -50.0 / 180 * PI;
		MERSI_ParaUpLoad.angle[i][1] = 50.0 / 180 * PI;
	}

	//是否外部定标
	MERSI_ParaUpLoad.excalibflag = false;

	//可见光通道定标系数 3个通道（一组是A面，一组是B面）
	float si1[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, };
	float si2[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, };
	float si3[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, };
	float si4[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, };
	float si5[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, };

	Calibratedata_VIS vis_cb[MERSI_CH_VIS_ALL] =
	{
		Calibratedata_VIS(si1),
		Calibratedata_VIS(si2),
		Calibratedata_VIS(si3),
		Calibratedata_VIS(si4),
		Calibratedata_VIS(si5)
	};
	memcpy(MERSI_ParaUpLoad.vis_cb, vis_cb, sizeof(Calibratedata_VIS)* (MERSI_CH_VIS_ALL));

	//红外通道定标系数 3个通道（一组是A面，一组是B面）（先0次、后1次、再2次）
	float dij1[5][2][3] = { 264.9727,0.013069495,5.74E-07,264.95203,0.01306862,5.78E-07,
							265.13962,0.013078901,5.82E-07,265.11078,0.013091987,5.83E-07,
							265.06598,0.013027567,5.83E-07,265.02896,0.013050418,5.82E-07,
							265.24222,0.013076387,5.64E-07,265.2163,0.013087287,5.64E-07,
							265.05917,0.013038509,5.65E-07,265.02866,0.013050461,5.66E-07 };
	float dij2[5][2][3] = { 262,0.0152,3.23E-07,262,0.0152,0.000000324,
							262,0.0152,3.37E-07,262,0.0152,0.000000339,
							262,0.0152,3.29E-07,262,0.0152,0.000000329,
							262,0.0152,3.18E-07,262,0.0152,0.000000314,
							262,0.0151,3.24E-07,262,0.0151,0.000000328};
	float dij3[5][2][3] = { 262,0.0153,3.12E-07,262,0.0153,0.000000312,
							262,0.0152,3.26E-07,262,0.0152,0.000000328,
							262,0.0152,3.18E-07,262,0.0152,0.000000318,
							262,0.0153,3.07E-07,262,0.0153,0.000000303,
							262,0.0153,3.01E-07,262,0.0152,0.000000317 };
	float a0a21[2][10][2] = { 2.53E-02,-4.23E-09,2.76E-02,-4.36E-09,2.45E-02,-4.35E-09,2.23E-02,-4.40E-09,2.12E-02,-5.16E-09,2.00E-02,-4.80E-09,1.89E-02,-4.52E-09,1.87E-02,-4.91E-09,1.92E-02,-4.52E-09,2.20E-02,-4.66E-09,
							2.50E-02,-4.16E-09,2.74E-02,-4.35E-09,2.41E-02,-4.39E-09,2.21E-02,-4.51E-09,2.10E-02,-5.24E-09,1.97E-02,-4.88E-09,1.87E-02,-4.57E-09,1.86E-02,-4.85E-09,1.90E-02,-4.53E-09,2.17E-02,-4.77E-09 };
	float a0a22[2][10][2] = { 2.55E+00, 6.67E-07,1.67E+00, 6.33E-07,5.46E-01,7.23E-07, 2.28E-01, 7.00E-07,8.84E-02, 7.26E-07,5.37E-02, 7.69E-07,2.15E-02, 7.92E-07,5.56E-03, 7.76E-07,-5.69E-02, 8.14E-07,-6.00E-02,8.09E-07,
							2.53E+00,6.71E-07,1.65E+00,6.33E-07,5.31E-01,7.28E-07,2.10E-01,7.02E-07,6.95E-02,7.30E-07,3.24E-02,7.67E-07,5.84E-03,7.94E-07,-1.89E-02,7.78E-07,-7.36E-02,8.17E-07,-7.70E-02,8.12E-07 };
	float a0a23[2][10][2] = { 1.42E+00,4.93E-07,7.43E-01,4.91E-07,3.92E-01,5.75E-07,4.38E-01,5.53E-07,4.06E-01, 5.64E-07,3.50E-01,5.43E-07,2.87E-01,5.31E-07,2.56E-01,5.55E-07,1.52E-01,6.13E-07,1.74E-01,6.05E-07,
							1.36E+00,4.96E-07,7.13E-01,4.92E-07,3.69E-01,5.82E-07,4.05E-01,5.52E-07,3.75E-01,5.66E-07,3.23E-01,5.46E-07,2.53E-01,5.28E-07,2.32E-01,5.62E-07,1.11E-01,6.18E-07,0.162565,6.13E-07 };
	float Vc1[2][10] = { 2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,
						2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4,2627.06592*1e-4 };
	float Vc2[2][10] = { 929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,
						929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4,929.8293569*1e-4 };
	float Vc3[2][10] = { 831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,
						831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4,831.1266709*1e-4};

	float A1[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0 };
	float A2[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0 };
	float A3[2][10][2] = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
							1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,};

	Calibratedata_IR ir_cb[MERSI_CH_IR] =
	{
		Calibratedata_IR(dij1,a0a21,Vc1,A1),
		Calibratedata_IR(dij2,a0a22,Vc2,A2),
		Calibratedata_IR(dij3,a0a23,Vc3,A3)
	};
	memcpy(MERSI_ParaUpLoad.ir_cb, ir_cb, sizeof(Calibratedata_IR)* MERSI_CH_IR);
	
}



/*-------------------解包函数------------------*/

//解包数据检查
template<class T>
int ChecksData(const T &sdata)
{
	double angmax = 1000.0;
	double tmax = 100000.0;

	//姿态数据
	if (fabs(sdata.attdata.Phi) > angmax || fabs(sdata.attdata.Theta) > angmax || fabs(sdata.attdata.Psi) > angmax)
		return 1;

	//三个时间检查：载荷、姿态、GPS
	if (fabs(sdata.attdata.Timetag - sdata.camdata[0].Timetag) > tmax || fabs(sdata.gpsdata.Timetag - sdata.camdata[0].Timetag) > tmax)
		return 2;

	return 0;
}


//中分解包
void MERSISrc2Data(char *odata, MERSIsrcData &sdata)
{
	ushort packhead;
	ushort atemp, btemp, ctemp, dtemp, etemp, ftemp;
	unsigned char block[4];
	bool abflag;
	uint Pack_Seque;
	double Timetag, PTimetag, ZTTimetag;
	double Day, MS, neiBu;		            //广播时间码、时间间隔、内部计时器
	float Phi, Theta, Psi;
	double Vx, Vy, Vz;
	double Px, Py, Pz;

	//包头
	for (int c = 0; c < 6; c++)
	{
		packhead = 0;
		atemp = *(odata++);
		btemp = *(odata++);
		packhead = mix2(atemp, btemp);
		if (packhead != 0xAA55)
		{
			printf("head error\n");
			return;
		}
	}
	//A B面
	atemp = *(odata++);
	abflag = atemp & 0x01;

	odata += 3;//跳过

	for (int k = 0; k < MERSI_CH_DEAL; k++)
	{
		sdata.camdata[k].ABflag = abflag;
	}

	atemp = *(odata++);
	btemp = *(odata++);
	Day = (double)mix2(atemp, btemp) * 24 * 60 * 60 * 1000;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	MS = (double)mix4(atemp, btemp, ctemp, dtemp) / 10.0;

	Timetag = Day + MS;//可调

	for (int k = 0; k < MERSI_CH_DEAL; k++)
	{
		sdata.camdata[k].Timetag = Timetag;
	}

	odata += 216;//跳过

	//内部守时
	Timetag = 0;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	etemp = *(odata++);
	ftemp = *(odata++);
	neiBu = (double)mix6(atemp, btemp, ctemp, dtemp, etemp, ftemp) * 16 / 1000.0;

	atemp = *(odata++);
	btemp = *(odata++);
	Day = (double)mix2(atemp, btemp) * 24 * 60 * 60 * 1000;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	MS = (double)mix4(atemp, btemp, ctemp, dtemp) / 10.0;

	Timetag = Day + MS + neiBu + 413.61;

	for (int k = 0; k < MERSI_CH_DEAL; k++)
	{
		sdata.camdata[k].FirstPointTimetag = Timetag;
	}

	odata += 8;//跳过

	//姿态信息
	atemp = *(odata++);
	btemp = *(odata++);
	Day = (double)mix2(atemp, btemp) * 24 * 60 * 60 * 1000;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	MS = (double)mix4(atemp, btemp, ctemp, dtemp) / 10.0;

	PTimetag = Day + MS;

	odata += 2;//跳过

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Px = (double)(int)mix4(atemp, btemp, ctemp, dtemp) / 100.0;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Py = (double)(int)mix4(atemp, btemp, ctemp, dtemp) / 100.0;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Pz = (double)(int)mix4(atemp, btemp, ctemp, dtemp) / 100.0;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Vx = (double)(int)mix4(atemp, btemp, ctemp, dtemp) / 10000.0;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Vy = (double)(int)mix4(atemp, btemp, ctemp, dtemp) / 10000.0;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Vz = (double)(int)mix4(atemp, btemp, ctemp, dtemp) / 10000.0;

	sdata.gpsdata.Vx = Vx;
	sdata.gpsdata.Vy = Vy;
	sdata.gpsdata.Vz = Vz;
	sdata.gpsdata.Px = Px;
	sdata.gpsdata.Py = Py;
	sdata.gpsdata.Pz = Pz;

	odata += 86;//跳过

	//姿态信息PTime
	atemp = *(odata++);
	btemp = *(odata++);
	Day = (double)mix2(atemp, btemp) * 24 * 60 * 60 * 1000;

	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	MS = (double)mix4(atemp, btemp, ctemp, dtemp) / 10.0;

	ZTTimetag = Day + MS;

	block[3] = *(odata++);
	block[2] = *(odata++);
	block[1] = *(odata++);
	block[0] = *(odata++);
	memcpy(&Phi, block, 4);

	block[3] = *(odata++);
	block[2] = *(odata++);
	block[1] = *(odata++);
	block[0] = *(odata++);
	memcpy(&Theta, block, 4);

	block[3] = *(odata++);
	block[2] = *(odata++);
	block[1] = *(odata++);
	block[0] = *(odata++);
	memcpy(&Psi, block, 4);

	sdata.gpsdata.Timetag = PTimetag;
	sdata.attdata.Timetag = ZTTimetag;
	sdata.attdata.Theta = Theta / 180 * PI;
	sdata.attdata.Psi = Psi / 180 * PI;
	sdata.attdata.Phi = Phi / 180 * PI;

	odata += 152;//跳过剩余信息数据

	for (int i = 0; i < 8 / 2; i++)
	{
		atemp = *(odata++);
		btemp = *(odata++);
		ctemp = *(odata++);
		three2two(&atemp, &btemp, &ctemp);

		for (int k = 0; k < MERSI_CH_DEAL; k++)
		{
			sdata.camdata[k].Black_tem[i * 2] = atemp;
			sdata.camdata[k].Black_tem[i * 2 + 1] = btemp;
		}
	}	

	odata += 1200;

	//读取冷空间信息
	for (int k = 0; k < MERSI_CH_ALL; k++)
	{
		switch (k)
		{
		case 0:
		case 1:
		case 2:
			for (int i = 0; i < 200 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[k].Cold_ch[i * 2] = atemp;
				sdata.camdata[k].Cold_ch[i * 2 + 1] = btemp;
			}
			break;
		case 5:
			for (int i = 0; i < 200 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[3].Cold_ch[i * 2] = atemp;
				sdata.camdata[3].Cold_ch[i * 2 + 1] = btemp;
			}
			break;
		case 6:
			for (int i = 0; i < 200 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[4].Cold_ch[i * 2] = atemp;
				sdata.camdata[4].Cold_ch[i * 2 + 1] = btemp;
			}
			break;
		case 7:
			for (int i = 0; i < 200 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[5].Cold_ch[i * 2] = atemp;
				sdata.camdata[5].Cold_ch[i * 2 + 1] = btemp;
			}
			break;
		default:
			odata += 300;
			break;
		}
	}

	//读取参考黑体信息
	for (int k = 0; k < MERSI_CH_ALL; k++)
	{
		switch (k)
		{
		case 0:
		case 1:
		case 2:
			for (int i = 0; i < 100 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[k].Black_ch[i * 2] = atemp;
				sdata.camdata[k].Black_ch[i * 2 + 1] = btemp;
			}
			break;
		case 5:
			for (int i = 0; i < 100 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[3].Black_ch[i * 2] = atemp;
				sdata.camdata[3].Black_ch[i * 2 + 1] = btemp;
			}
			break;
		case 6:
			for (int i = 0; i < 100 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[4].Black_ch[i * 2] = atemp;
				sdata.camdata[4].Black_ch[i * 2 + 1] = btemp;
			}
			break;
		case 7:
			for (int i = 0; i < 100 / 2; i++)
			{
				atemp = *(odata++);
				btemp = *(odata++);
				ctemp = *(odata++);
				three2two(&atemp, &btemp, &ctemp);

				sdata.camdata[5].Black_ch[i * 2] = atemp;
				sdata.camdata[5].Black_ch[i * 2 + 1] = btemp;
			}
			break;
		default:
			odata += 150;
			break;
		}
	}

	int index = 0;
	//读取像素信息
	for (int k = 0; k < MERSI_CH_ALL; k++)
	{
		switch (k)
		{
			case 0:
			case 1:
			case 2:
				for (int j = 0; j < MERSI_BORESIGHT; j++)
				{
					odata += 12;//每行数据需去除前12字节
					index = j*MERSI_SAMPLE;
					for (int i = 0; i < MERSI_SAMPLE / 2; i++)
					{
						atemp = *(odata++);
						btemp = *(odata++);
						ctemp = *(odata++);
						three2two(&atemp, &btemp, &ctemp);

						sdata.camdata[k].Camera_ch[i * 2 + index] = atemp;
						sdata.camdata[k].Camera_ch[(i * 2 + 1) + index] = btemp;
					}
				}
				break;
			case 5:
				for (int j = 0; j < MERSI_BORESIGHT; j++)
				{
					odata += 12;
					index = j*MERSI_SAMPLE;
					for (int i = 0; i < MERSI_SAMPLE / 2; i++)
					{
						atemp = *(odata++);
						btemp = *(odata++);
						ctemp = *(odata++);
						three2two(&atemp, &btemp, &ctemp);

						sdata.camdata[3].Camera_ch[i * 2 + index] = atemp;
						sdata.camdata[3].Camera_ch[(i * 2 + 1) + index] = btemp;
					}
				}
				break;
			case 6:
				for (int j = 0; j < MERSI_BORESIGHT; j++)
				{
					odata += 12;
					index = j*MERSI_SAMPLE;
					for (int i = 0; i < MERSI_SAMPLE / 2; i++)
					{
						atemp = *(odata++);
						btemp = *(odata++);
						ctemp = *(odata++);
						three2two(&atemp, &btemp, &ctemp);

						sdata.camdata[4].Camera_ch[i * 2 + index] = atemp;
						sdata.camdata[4].Camera_ch[(i * 2 + 1) + index] = btemp;
					}
				}
				break;
			case 7:
				for (int j = 0; j < MERSI_BORESIGHT; j++)
				{
					odata += 12;
					index = j*MERSI_SAMPLE;
					for (int i = 0; i < MERSI_SAMPLE / 2; i++)
					{
						atemp = *(odata++);
						btemp = *(odata++);
						ctemp = *(odata++);
						three2two(&atemp, &btemp, &ctemp);

						sdata.camdata[5].Camera_ch[i * 2 + index] = atemp;
						sdata.camdata[5].Camera_ch[(i * 2 + 1) + index] = btemp;
					}
				}
				break;
			default:
				odata += 23520;
				break;
		}
		
	}

	return;
}



//中分收数
bool MERSIReadOnePack(
	char												*srcpack,
	deque<PayloadData, MERSI_ORG_DEQUE_SIZE>			*D_CamData,
	deque<AttitudeData, MERSI_ORG_DEQUE_SIZE>			*D_AttData,
	deque<GPSData, MERSI_ORG_DEQUE_SIZE>				*D_GPSData
	)
{
	MERSIsrcData sdata;
	//解包
	MERSISrc2Data(srcpack, sdata);

	//三类数据拆包
	if (ChecksData(sdata) == 0)
	{
		for (int i = 0; i < MERSI_CH_DEAL; i++)
		{
			D_CamData[i].push_back(sdata.camdata[i]);


			if (D_AttData[i].empty() || sdata.attdata.Timetag > D_AttData[i].back().Timetag)
				D_AttData[i].push_back(sdata.attdata);

			if (D_GPSData[i].empty() || sdata.gpsdata.Timetag > D_GPSData[i].back().Timetag)
				D_GPSData[i].push_back(sdata.gpsdata);
		}

		return true;
	}
	return false;
}


/*-------------------1553B解包函数------------------*/


//1553B解包算法
void B1553Src2Data(char *odata, GPSData &sdata)
{
	ushort atemp, btemp, ctemp, dtemp, etemp, ftemp;
	double daytime, PTimetag;
	double Vx, Vy, Vz;
	double Px, Py, Pz;

	//定位标志
	atemp = *(odata++);
	if (atemp && 0x000f == 0)
		return;
	odata += 1;

	//定位数据
	atemp = *(odata++);
	btemp = *(odata++);
	daytime = (double)mix2(atemp, btemp) * 24 * 3600 * 1000;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	etemp = *(odata++);
	ftemp = *(odata++);
	PTimetag = daytime + (double)mix4(atemp, btemp, ctemp, dtemp) / 10.0+ (double)mix2(etemp, ftemp)*1e-6;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Px = ((double)(short)mix2(atemp, btemp)*pow(2.0, 16) + mix2(ctemp, dtemp)) / 100.0;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Py = ((double)(short)mix2(atemp, btemp)*pow(2.0, 16) + mix2(ctemp, dtemp)) / 100.0;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Pz = ((double)(short)mix2(atemp, btemp)*pow(2.0, 16) + mix2(ctemp, dtemp)) / 100.0;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Vx = ((double)(short)mix2(atemp, btemp)*pow(2.0, 16) + mix2(ctemp, dtemp)) / 10000.0;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Vy = ((double)(short)mix2(atemp, btemp)*pow(2.0, 16) + mix2(ctemp, dtemp)) / 10000.0;
	atemp = *(odata++);
	btemp = *(odata++);
	ctemp = *(odata++);
	dtemp = *(odata++);
	Vz = ((double)(short)mix2(atemp, btemp)*pow(2.0, 16) + mix2(ctemp, dtemp)) / 10000.0;

	sdata.Px = Px;
	sdata.Py = Py;
	sdata.Pz = Pz;
	sdata.Vx = Vx;
	sdata.Vy = Vy;
	sdata.Vz = Vz;
	sdata.Timetag = PTimetag;

	return;
}


//1553B数据解包
bool B1553ReadOnePack(
	char											*srcpack,
	deque<GPSData, MERSI_ORG_DEQUE_SIZE>			&D_GRGPSData
	)
{
	GPSData sdata;
	//解包
	B1553Src2Data(srcpack, sdata);

	if (D_GRGPSData.empty() || sdata.Timetag > D_GRGPSData.back().Timetag)
		D_GRGPSData.push_back(sdata);

	return true;
}

