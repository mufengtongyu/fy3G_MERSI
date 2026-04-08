#include <iostream>
#include <thread>
#include <winsock2.h>
using namespace std;


/*
fy中分载荷数据处理
*/
#include "GeoFunction.h"        //通用函数、数据
#include "MERSI_Receive.h"      //载荷、1553b数据接收函
#include "Location.h"           //定位定标接口函数
#include "Resample.h"           //重采样接口函数
#include "MERSI_GeoLocation.h"  //定位定标算法函数
#include "GR_GeoLocation.h"     //新网格生成算法函数
#include "MERSI_Global.h"       //全球拼图算法函数
#include "MERSI_QS.h"			//快视图算法函数

//数据列表
char origindata[MERSI_FRAMELENGTH];                                                    //原始载荷数据
char origindata_1553[B1553_FRAMELENGTH];                                               //1553B数据
MERSIUpload mersi_para;                                                                //上注数据

//全局变量
double grInitTime;						                                               //新网格计算起始时间
ushort serial_num[2][6] = {0};                                                         //序列号 定位定标/重采样+6个通道
ushort serial_gr = 0;                                                                  //序列号 新网格
double timegap1, timegap2, timegap3, timegap4, timegap5, timegap6, timegap7, timegap8; //测试算法运行时间
//全球拼图
ushort serial_qqpt1[3] = { 0 };                                                        //序列号1 全球拼图
ushort serial_qqpt2 = 0;                                                               //序列号2 全球拼图
GeoLonLatPoint qqpt_add[MERSI_CH_QQPT][MERSI_BORESIGHT*MERSI_SAMPLE];                  //全球拼图新增点数
float qqpt[MERSI_CH_QQPT][MERSI_QQPT_COL][MERSI_QQPT_ROW] = { 0 };                     //全球拼图
//快视图
ushort serial_qs[2] = { 0 };														   //序号 快视图

namespace EMIF  //解包队列
{
	//载荷原始数据（用于定位定标）
	namespace MERSI
	{
		deque<PayloadData, MERSI_ORG_DEQUE_SIZE>			D_CamData[MERSI_CH_DEAL];	   //中分解包载荷数据队列
		deque<AttitudeData, MERSI_ORG_DEQUE_SIZE>			D_AttData[MERSI_CH_DEAL];	   //中分解包姿态数据队列
		deque<GPSData, MERSI_ORG_DEQUE_SIZE>				D_GPSData[MERSI_CH_DEAL];	   //中分解包GPS数据队列
	}

	//1553B数据（用于新网格生成）
	namespace GRID
	{
		deque<GPSData, MERSI_ORG_DEQUE_SIZE>				D_GPSData;					   //1553B解包GPS数据队列
	}
}

namespace PAYLOAD  //定位定标、重采样过程数据存储
{
	namespace MERSI
	{
		//载荷数据定位定标后数据（用于重采样）
		deque<PayloadResampleGeoData, MERSI_GEO_DEQUE_SIZE>	    D_MERSI_GeoData[MERSI_CH_DEAL];		//中分定位定标数据队列

		//新网格生成结果（用于重采样）
		deque<GridResampleGeoData, MERSI_RESAM_DEQUE_SIZE>		D_GR_GeoData[MERSI_CH_DEAL];		//中分新网格定位数据队列

		//载荷数据重采样结果——用于全球拼图
		deque<ResampleResultGeoData, MERSI_RESAM_DEQUE_SIZE>	D_MERSI_Resam_QQPT[MERSI_CH_QQPT];

		//载荷数据重采样结果——用于可见快视图
		deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>	D_MERSI_Resam_VISQS[MERSI_CH_QQPT];

		//载荷数据重采样结果——用于红外快视图
		deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>	D_MERSI_Resam_IRQS;
	}
}

namespace SRIO  //定位定标、重采样结果数据存储
{
	namespace MERSI
	{
		//载荷数据定位定标结果（用于下传）
		deque<LocationPacketGeoData, MERSI_GEO_DEQUE_SIZE>		D_MERSI_Geo_Pack[MERSI_CH_DEAL];	//中分定位定标下传队列

		//新网格数据产品
		deque<GRPacketGeoData, MERSI_RESAM_DEQUE_SIZE>          D_GR_Geo_Pack;						//新网格产品下传队列

		//载荷数据重采样投影结果（用于FPGA像素合并）
		deque<ResamplePacketGeoData, MERSI_RESAM_DEQUE_SIZE>	D_MERSI_Resam_FPGA[MERSI_CH_DEAL];	//中分重采样送FPGA队列

		//载荷数据重采样结果
		deque<ResampleResultGeoData, MERSI_RESAM_DEQUE_SIZE>	D_MERSI_Resam_Pack[MERSI_CH_DEAL];	//中分重采样下传队列

		//载荷数据全球拼图中间包
		deque<QQPTPacketGeoData1, MERSI_RESAM_DEQUE_SIZE>       D_MERSI_QQPT_Pack1[MERSI_CH_QQPT];	//中分全球拼图下传队列
		//载荷数据全球拼图结果
		deque<QQPTPacketGeoData2, MERSI_GEO_DEQUE_SIZE>         D_MERSI_QQPT_Pack2;					//中分全球拼图下传队列

		//载荷数据可见快视图结果
		deque<VISQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>       D_MERSI_VISQS_Pack;					//中分可见快视图下传队列
		//载荷数据红外快视图结果
		deque<IRQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>       D_MERSI_IRQS_Pack;					//中分红外快视图下传队列
	}

	//遥测传输数据
	TelemetePacket TelPack;
}

//代码测试使用——测试算法运行时间
#define getClock() clock()
#define getTime(EndTime, StartTime) difftime((EndTime), (StartTime))
//代码测试使用——程序睡眠
void sleep(uint microsecond)
{
	long long c_start, c_end;

	c_start = getClock();
	c_end = getClock();
	while (getTime(c_end, c_start) < microsecond)
	{
		c_end = getClock();
	}
}

//dsp各个核程序
//dsp core01 接收载荷数据
void thread_core01()
{
	//参数上注
	MERSIParaLoad(mersi_para);
	
	//文件上注
	/*	FILE *fup;
	char upname[128] = "G:\\FY3G\\9 updata\\test_up_FY3G_MERSI_20230723_01.dat";
	fopen_s(&fup, upname, "rb");
	if (!fup)
	{
		printf("up File Open Failed!\n");
	}
	else
	{
		fseek(fup, 0, 2);
		long upLength = ftell(fup);
		fseek(fup, 4, 0);

		fread(&mersi_para, sizeof(MERSIUpload), 1, fup);
		fclose(fup);
	}
	*/

	//计数
	int mersirecv_ind = 0;

	//载荷原始数据接收（804完成）
	char mersifname[128] = "C:\\Users\\Administrator\\Desktop\\风三09星\\FY3G_MERSI_20230724_0025_40min_taifeng.dat";
	unsigned long long MERSIFileLength = 0;
	long long StartTime, EndTime, Timegap;

	FILE *fpir;
	fopen_s(&fpir, mersifname, "rb");
	if (!fpir)
	{
		printf("MERSI File Open Failed!\n");
	}
	else
	{
		fseek(fpir, 0, 2);
		MERSIFileLength = ftell(fpir);
		fseek(fpir, 0, 0);
	}

	printf("core01 OK\n");
	bool isOver = false;

	while (true)
	{
		sleep(664);

		//StartTime = getClock();
		if (isOver)
		{
			break;
		}

		if (ftell(fpir) < MERSIFileLength)
		{
			fread(&origindata, MERSI_FRAMELENGTH, 1, fpir);
			//载荷原始数据解包
			MERSIReadOnePack(origindata, EMIF::MERSI::D_CamData, EMIF::MERSI::D_AttData, EMIF::MERSI::D_GPSData);
	
			//EndTime = getClock();

			//Timegap = getTime(EndTime, StartTime);//注意范围

			SRIO::TelPack.mersigeo.RecieveCount = mersirecv_ind++; //遥测 MERSI 接收包计数
		}
		else
		{
			isOver = true;
		}
	}
	fclose(fpir);
}

//dsp core02 接收1553B数据
void thread_core02()
{
	//1553B数据接收（804完成）
	char m1553bfname[128] = "C:\\Users\\Administrator\\Desktop\\风三09星\\FY3G_GNOS_20230724_0025_40min.dat";
	unsigned long long M1553BFileLength = 0;
	//计数
	int grrecv_ind = 0;
	long long StartTime, EndTime, Timegap;

	FILE *fpir;
	fopen_s(&fpir, m1553bfname, "rb");
	if (!fpir)
	{
		printf("1553b File Open Failed!\n");
	}
	else
	{
		fseek(fpir, 0, 2);
		M1553BFileLength = ftell(fpir);
		fseek(fpir, 0, 0);
	}

	printf("core02 OK\n");
	bool isOver = false;

	while (true)
	{
		sleep(1000);

		//StartTime = getClock();
		if (isOver)
		{
			break;
		}

		if (ftell(fpir) < M1553BFileLength)
		{
			fread(&origindata_1553, B1553_FRAMELENGTH, 1, fpir);
			//1553B数据解包
			B1553ReadOnePack(origindata_1553, EMIF::GRID::D_GPSData);

			if (grInitTime < 1.0 && EMIF::GRID::D_GPSData.size()>5 && EMIF::GRID::D_GPSData[4].Timetag > 1.0)//初始化网格时间
				grInitTime = EMIF::GRID::D_GPSData[4].Timetag;

			//EndTime = getClock();

			//Timegap = getTime(EndTime, StartTime);//注意范围

			SRIO::TelPack.grgeo.RecieveCount = grrecv_ind++; //遥测 新网格接收包计数
		}
		else
		{
			isOver = true;
		}
	}
	fclose(fpir);
}


//core1 中分定位定标
void thread_core1()
{
	sleep(2500);
	//上注参数更新
	MERSI_GeoLocation MERSI_Geo[3];
	for (int i = 0; i < 3; i++)
	{
		MERSI_Geo[i].Initial(mersi_para, i);
	}

	GR_GeoLocation GR_Geo;
	
	//计数
	int mersigeo_ind0 = 0;
	int mersigeo_ind1 = 0;
	int mersigeo_ind2 = 0;
	int grgeo_ind = 0;
	long long StartTime, EndTime;

	printf("core1 OK\n");
	while (true)
	{
		for (int i = 0; i < 3; i++)
		{
			//定位定标算法——通道1-3
			StartTime = getClock();
			if (MERSIGeoCalib(i, MERSI_Geo[i], serial_num[0][i], EMIF::MERSI::D_CamData[i], EMIF::MERSI::D_AttData[i], EMIF::MERSI::D_GPSData[i], SRIO::MERSI::D_MERSI_Geo_Pack[i], PAYLOAD::MERSI::D_MERSI_GeoData[i]))
			{
				mersigeo_ind0++;
				EndTime = getClock();

				if (i == 0) {
					SRIO::TelPack.mersigeo.GeoOnceTime = (uchar)getTime(EndTime, StartTime);//遥测 MERSI 单次耗时
				}
			}
			if (i == 0)
			{
				SRIO::TelPack.mersigeo.CacheCount = EMIF::MERSI::D_CamData[0].size();//遥测 MERSI 缓存包数
				SRIO::TelPack.mersigeo.AttitudeDequeLength = EMIF::MERSI::D_AttData[0].size();//遥测 MERSI 姿态数据队列长度
				SRIO::TelPack.mersigeo.GPSDequeLength = EMIF::MERSI::D_GPSData[0].size();//遥测 MERSI GPS数据队列长度
				SRIO::TelPack.mersigeo.OrbitDequeLength = 0;//遥测 MERSI 轨道数据队列长度
				SRIO::TelPack.mersigeo.GeoOverCount = mersigeo_ind0;//遥测 MERSI 完成计数
			}
		}

		//新网格生成算法
		StartTime = getClock();
		if (GRGeoCalib(GR_Geo, serial_gr, grInitTime, EMIF::GRID::D_GPSData, SRIO::MERSI::D_GR_Geo_Pack, PAYLOAD::MERSI::D_GR_GeoData))
		{
			grgeo_ind++;

			EndTime = getClock();

			SRIO::TelPack.grgeo.GeoOnceTime = (uchar)getTime(EndTime, StartTime);//遥测 新网格 单次耗时
		}

		SRIO::TelPack.grgeo.CacheCount = SRIO::MERSI::D_GR_Geo_Pack.size();//遥测 新网格 缓存包数
		SRIO::TelPack.grgeo.AttitudeDequeLength = 0;//遥测 新网格 姿态数据队列长度
		SRIO::TelPack.grgeo.GPSDequeLength = EMIF::GRID::D_GPSData.size();//遥测 新网格 GPS数据队列长度
		SRIO::TelPack.grgeo.OrbitDequeLength = 0;//遥测 新网格 轨道数据队列长度
		SRIO::TelPack.grgeo.GeoOverCount = grgeo_ind;//遥测 新网格 完成计数
	}
}


//core2 中分定位定标
void thread_core2()
{
	sleep(2500);
	//参数上注
	//上注参数更新
	MERSI_GeoLocation MERSI_Geo[3];
	for (int i = 0; i < 3; i++)
	{
		MERSI_Geo[i].Initial(mersi_para, 5+i);
	}
	
	//计数
	int mersigeo_ind[3] = { 0 };
	long long StartTime, EndTime;

	printf("core2 OK\n");
	while (true)
	{
		for (int i = 0; i < 3; i++)
		{
			//定位定标算法——通道6-8
			StartTime = getClock();
			if (MERSIGeoCalib(5+i, MERSI_Geo[i], serial_num[0][3+i], EMIF::MERSI::D_CamData[3+i], EMIF::MERSI::D_AttData[3+i], EMIF::MERSI::D_GPSData[3+i], SRIO::MERSI::D_MERSI_Geo_Pack[3+i], PAYLOAD::MERSI::D_MERSI_GeoData[3+i]))
			{
				mersigeo_ind[i]++;
				EndTime = getClock();
			}
		}
	}
}




//core5 中分重采样
void thread_core3()
{
	int mersiresam_ind[3] = { 0 };

	long long StartTime, EndTime, diffTime;

	printf("core3 OK\n");
	while (true)
	{
		for (int i = 0; i < 3; i++)
		{
			//中分重采样算法——通道1-3
			StartTime = getClock();
			if (MERSIResample(i, serial_num[1][i], PAYLOAD::MERSI::D_MERSI_GeoData[i], PAYLOAD::MERSI::D_GR_GeoData[i], SRIO::MERSI::D_MERSI_Resam_FPGA[i], SRIO::MERSI::D_MERSI_Resam_Pack[i], PAYLOAD::MERSI::D_MERSI_Resam_QQPT[i], PAYLOAD::MERSI::D_MERSI_Resam_VISQS[i]))
			{
				mersiresam_ind[i]++;

				EndTime = getClock();
				diffTime = EndTime - StartTime;
				if (i == 0)
				{
					SRIO::TelPack.mersiresam1.ResamOnceTime = (uchar)(getTime(EndTime, StartTime));//遥测 MERSI1 投影耗时
				}
			}

			if (i == 0)
			{
				SRIO::TelPack.mersiresam1.PayLoadDequeLength = PAYLOAD::MERSI::D_MERSI_GeoData[0].size();//遥测 MERSI1 定位定标队列长度
				SRIO::TelPack.mersiresam1.GridDequeLength = PAYLOAD::MERSI::D_GR_GeoData[0].size();//遥测 MERSI1 新网格定位队列长度
				SRIO::TelPack.mersiresam1.ResamOverCount = mersiresam_ind[0];//遥测 MERSI1 投影完成数
			}
		}
	}
}

//core6 中分重采样
void thread_core4()
{
	int mersiresam_ind[3] = { 0 };
	
	long long StartTime, EndTime;
	printf("core4 OK\n");
	while (true)
	{
		for (int i = 0; i < 3; i++)
		{
			//中分重采样算法——通道6-8
			StartTime = getClock();
			if (MERSIResample(5+i, serial_num[1][3+i], PAYLOAD::MERSI::D_MERSI_GeoData[3+i], PAYLOAD::MERSI::D_GR_GeoData[3+i], SRIO::MERSI::D_MERSI_Resam_FPGA[3+i], SRIO::MERSI::D_MERSI_Resam_Pack[3+i], PAYLOAD::MERSI::D_MERSI_Resam_QQPT[0+i], PAYLOAD::MERSI::D_MERSI_Resam_IRQS))
			{
				mersiresam_ind[i]++;

				EndTime = getClock();
				if (i == 0)
				{
					SRIO::TelPack.mersiresam2.ResamOnceTime = (uchar)(getTime(EndTime, StartTime));//遥测 MERSI2 投影耗时
				}
			}
			if (i == 0)
			{
				SRIO::TelPack.mersiresam2.PayLoadDequeLength = PAYLOAD::MERSI::D_MERSI_GeoData[3].size();//遥测 MERSI2 定位定标队列长度
				SRIO::TelPack.mersiresam2.GridDequeLength = PAYLOAD::MERSI::D_GR_GeoData[3].size();//遥测 MERSI2 新网格定位队列长度
				SRIO::TelPack.mersiresam2.ResamOverCount = mersiresam_ind[0];//遥测 MERSI2 投影完成数
			}
		}
	}
}

//core6 中分辨率光谱成像仪全球拼图
void thread_core60()
{
	int mersiqqpt_ind = 0;
	long long StartTime, EndTime;
	printf("core6 OK\n");
	while (true)
	{
		//全球拼图算法1
		for (int i = 0; i < 3; i++)
		{
			if (MERSIQqptPack1(i, serial_qqpt1[i], qqpt_add[i], PAYLOAD::MERSI::D_MERSI_Resam_QQPT[i], SRIO::MERSI::D_MERSI_QQPT_Pack1[i]))
			{
				mersiqqpt_ind++;
			}
		}
	}
}

//core6 中分辨率光谱成像仪全球拼图
void thread_core61()
{
	int mersiqqpt_ind = 0;
	long long StartTime, EndTime;
	printf("core6 OK\n");
	while (true)
	{
		//全球拼图算法2
		if (MERSIQqptCal2(SRIO::MERSI::D_MERSI_QQPT_Pack1, qqpt, mersi_para.qqptlift))
		{
			mersiqqpt_ind++;
		}
		if ((mersiqqpt_ind) % 40 == 39)
		{
			MERSIQqptPack2(serial_qqpt2, mersi_para.qqptlift, qqpt, SRIO::MERSI::D_MERSI_QQPT_Pack2);
		}
	}
}



//core7 发送结果数据（804完成）
void thread_core70()
{
	printf("core70 OK\n");

	int grpack_ind = 0;
	int mersipack_ind = 0;
	int resampack_ind1 = 0;
	int resampack_ind2 = 0;

	char mersiresultname1[128] = "D:\\风三代码\\result\\mersiresult_geo_40min.dat";
	FILE *fp1;
	fopen_s(&fp1, mersiresultname1, "wb");
	fclose(fp1);

	char mersiresultname0[128] = "D:\\风三代码\\result\\mersiresult_gr_40min.dat";
	FILE *fp0;
	fopen_s(&fp0, mersiresultname0, "wb");
	fclose(fp0);

	char mersiresultname2[128] = "D:\\风三代码\\result\\mersiresult_touying_40min.dat";
	FILE *fp2;
	fopen_s(&fp2, mersiresultname2, "wb");
	fclose(fp2);

	char mersiresultname3[128] = "D:\\风三代码\\result\\mersiresult_resam_40min.dat";
	FILE *fp3;
	fopen_s(&fp3, mersiresultname3, "wb");
	fclose(fp3);

	while (true)
	{
		//中分定位定标
		/*fopen_s(&fp1, mersiresultname1, "ab");
		for (int k = 0; k < MERSI_CH_DEAL; k++)
		{
			if (SRIO::MERSI::D_MERSI_Geo_Pack[k].size() > 0)
			{
				fwrite(&SRIO::MERSI::D_MERSI_Geo_Pack[k].front(), sizeof(LocationPacketGeoData), 1, fp1);
				SRIO::MERSI::D_MERSI_Geo_Pack[k].pop_front();
				SRIO::TelPack.mersigeo.SendCount = mersipack_ind++;//遥测 MERSI 发送包计数
			}
		}
		fclose(fp1);

		//中分新网格
		fopen_s(&fp0, mersiresultname0, "ab");
		if (SRIO::MERSI::D_GR_Geo_Pack.size() > 0)
		{
			fwrite(&SRIO::MERSI::D_GR_Geo_Pack.front(), sizeof(GRPacketGeoData), 1, fp1);
			SRIO::MERSI::D_GR_Geo_Pack.pop_front();
			SRIO::TelPack.grgeo.SendCount = grpack_ind++;//遥测 新网格 发送包计数
		}
		fclose(fp0);*/

		//中分重采样_投影
		fopen_s(&fp2, mersiresultname2, "ab");
		for (int m = 0; m < MERSI_CH_DEAL; m++)
		{
			if (SRIO::MERSI::D_MERSI_Resam_FPGA[m].size() > 0)
			{
				if (m == 0)
				{
					SRIO::TelPack.mersiresam1.SendCount = resampack_ind1++;//遥测 MERSI1 数据发送数
					SRIO::TelPack.mersiresam1.TimeTag = timeformatedchange(SwapUShort(SRIO::MERSI::D_MERSI_Resam_FPGA[m].front().FirstPointTime.Timetag_day), SwapUInt(SRIO::MERSI::D_MERSI_Resam_FPGA[m].front().FirstPointTime.Timetag_ms));//遥测 MERSI1 头部时间
				}
				if (m == 3)
				{
					SRIO::TelPack.mersiresam2.SendCount = resampack_ind2++;//遥测 MERSI2 数据发送数
					SRIO::TelPack.mersiresam2.TimeTag = timeformatedchange(SwapUShort(SRIO::MERSI::D_MERSI_Resam_FPGA[m].front().FirstPointTime.Timetag_day), SwapUInt(SRIO::MERSI::D_MERSI_Resam_FPGA[m].front().FirstPointTime.Timetag_ms));//遥测 MERSI2 头部时间
				}

				fwrite(&SRIO::MERSI::D_MERSI_Resam_FPGA[m].front(), sizeof(ResamplePacketGeoData), 1, fp2);
				SRIO::MERSI::D_MERSI_Resam_FPGA[m].pop_front();
			}
		}
		fclose(fp2);

		//中分重采样
		/*fopen_s(&fp3, mersiresultname3, "ab");
		for (int m = 0; m < MERSI_CH_DEAL; m++)
		{
			if (SRIO::MERSI::D_MERSI_Resam_Pack[m].size() > 0)
			{
				fwrite(&SRIO::MERSI::D_MERSI_Resam_Pack[m].front(), sizeof(ResampleResultGeoData), 1, fp3);
				SRIO::MERSI::D_MERSI_Resam_Pack[m].pop_front();
			}
		}
		fclose(fp3);*/

	}
}


//core7 发送结果数据（804完成）
void thread_core71()
{
	printf("core71 OK\n");

	char mersicname3[128] = "D:\\风三代码\\result\\mersicalcu_qqpt1_40min.dat";
	FILE *fp3;
	fopen_s(&fp3, mersicname3, "wb");
	fclose(fp3);

	while (true)
	{
		//中分全球拼图
		fopen_s(&fp3, mersicname3, "ab");
		for (int i = 0; i < 3; i++)
		{
			if (SRIO::MERSI::D_MERSI_QQPT_Pack1[i].size() > 0)
			{
				fwrite(&SRIO::MERSI::D_MERSI_QQPT_Pack1[i].front(), sizeof(QQPTPacketGeoData1), 1, fp3);
				SRIO::MERSI::D_MERSI_QQPT_Pack1[i].pop_front();
			}
		}
		fclose(fp3);

	}
}

//core7 发送结果数据（804完成）
void thread_core72()
{
	printf("core72 OK\n");

	char mersicname3[128] = "D:\\风三代码\\result\\mersicalcu_qqpt_40min.dat";
	FILE *fp3;
	fopen_s(&fp3, mersicname3, "wb");
	fclose(fp3);

	while (true)
	{
		//sleep(60000);
		//MERSIQqptPack2(serial_qqpt2, mersi_para.qqptlift, qqpt, SRIO::MERSI::D_MERSI_QQPT_Pack2);

		//中分全球拼图
		fopen_s(&fp3, mersicname3, "ab");
		if (SRIO::MERSI::D_MERSI_QQPT_Pack2.size() > 0)
		{
			fwrite(&SRIO::MERSI::D_MERSI_QQPT_Pack2.front(), sizeof(QQPTPacketGeoData2), 1, fp3);
			SRIO::MERSI::D_MERSI_QQPT_Pack2.pop_front();
		}
		fclose(fp3);

	}
}

//void thread_core73()
//{
//	printf("core73 OK\n");
//
//	char mersiresultname0[128] = "D:\\风三代码\\result\\mersiresult_tm.dat";
//	FILE *fp0;
//	fopen_s(&fp0, mersiresultname0, "wb");
//	fclose(fp0);
//
//	while (true)
//	{
//		//中分遥测
//		fopen_s(&fp0, mersiresultname0, "ab");
//		sleep(1500);
//		fwrite(&SRIO::TelPack, sizeof(TelemetePacket), 1, fp0);
//				
//		fclose(fp0);
//	}
//}


void thread_core74()
{
	printf("core72 OK\n");

	char mersicname[128] = "D:\\风三代码\\result\\mersicalcu_visqs_40min2.dat";
	FILE *fp;
	fopen_s(&fp, mersicname, "wb");
	fclose(fp);

	char mersicname2[128] = "D:\\风三代码\\result\\mersicalcu_irqs_40min2.dat";
	FILE *fp2;
	fopen_s(&fp2, mersicname2, "wb");
	fclose(fp2);

	while (true)
	{
		//中分可见快视图
		fopen_s(&fp, mersicname, "ab");
		if (SRIO::MERSI::D_MERSI_VISQS_Pack.size() > 0)
		{
			fwrite(&SRIO::MERSI::D_MERSI_VISQS_Pack.front(), sizeof(VISQSeePacketGeoData), 1, fp);
			SRIO::MERSI::D_MERSI_VISQS_Pack.pop_front();
		}
		fclose(fp);

		//中分红外快视图
		fopen_s(&fp2, mersicname2, "ab");
		if (SRIO::MERSI::D_MERSI_IRQS_Pack.size() > 0)
		{
			fwrite(&SRIO::MERSI::D_MERSI_IRQS_Pack.front(), sizeof(IRQSeePacketGeoData), 1, fp2);
			SRIO::MERSI::D_MERSI_IRQS_Pack.pop_front();
		}
		fclose(fp2);

	}
}

VISQSeePacketGeoData visqs;
ushort visqstimes = 0;
IRQSeePacketGeoData irqs;
ushort irqstimes = 0;
//core9 中分辨率光谱成像仪快视图
void thread_core9()
{
	int mersivisqs_ind = 0;
	int mersiirqs_ind = 0;
	long long StartTime, EndTime;
	printf("core9 OK\n");
	while (true)
	{
		//快视图算法
		//if (MERSIVISQSeeCal(serial_qs[0], PAYLOAD::MERSI::D_MERSI_Resam_VISQS, SRIO::MERSI::D_MERSI_VISQS_Pack))
		//{
		//	mersivisqs_ind++;
		//}

		if (MERSIVISQSeeCal2(serial_qs[0], visqstimes, visqs, PAYLOAD::MERSI::D_MERSI_Resam_VISQS, SRIO::MERSI::D_MERSI_VISQS_Pack))
		{
			mersivisqs_ind++;
		}

		//if (MERSIIRQSeeCal(serial_qs[1], PAYLOAD::MERSI::D_MERSI_Resam_IRQS, SRIO::MERSI::D_MERSI_IRQS_Pack))
		//{
		//	mersiirqs_ind++;
		//}

		if (MERSIIRQSeeCal2(serial_qs[1], irqstimes, irqs, PAYLOAD::MERSI::D_MERSI_Resam_IRQS, SRIO::MERSI::D_MERSI_IRQS_Pack))
		{
			mersiirqs_ind++;
		}
	}
}

int main()
{
	//int a = sizeof(LocationPacketGeoData);//124838
	//int b = sizeof(GRPacketGeoData);//6272
	//int a = sizeof(ResamplePacketGeoData);//299648
	//int b = sizeof(ResamplePoint);
	//int c = sizeof(GeoPoint);
	//int d = sizeof(GeoXYZPoint);
	//int a = sizeof(ResampleResultGeoData);//12514
	//int a = sizeof(IRQSeePacketGeoData);
	//int a = sizeof(QQPTPacketGeoData1);//12508
	int a = sizeof(QQPTPacketGeoData2);//34560030

	thread t[] =
	{
		thread(thread_core01),
		thread(thread_core02),
		thread(thread_core1),
		thread(thread_core2),
		thread(thread_core3),
		thread(thread_core4),
		thread(thread_core60),//qqpt1
		thread(thread_core61),//qqpt2
		//thread(thread_core70),
		//thread(thread_core71),
		thread(thread_core72),
		//thread(thread_core73),
		//thread(thread_core74),
		//thread(thread_core9)//qs
	};

	for (int i = 0; i < sizeof(t) / sizeof(thread); i++)
	{
		t[i].join();
	}

	return 0;
}


