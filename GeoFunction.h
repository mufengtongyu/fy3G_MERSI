#pragma once

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>

typedef unsigned char		uchar;
typedef unsigned short		ushort;
typedef unsigned int		uint;
//大小端转换
ushort SwapUShort(ushort val);//short和ushort一样
uint SwapUInt(uint val);
float SwapFloat(float val);
double SwapDouble(double val);

#define PI					3.141592653589793				// pi常量
#define C1                  3.7427*pow(10,8)                // 辐射系数
#define C2                  14387.752
#define PI5000				15707.96326794896				// pi常量
#define PI10000				31415.92653589793				// pi常量

/*中分载荷基本参数*/
const int MERSI_FRAMELENGTH = 193518;			//中分包长
const int MERSI_SAMPLE = 1560;					//中分每通道采样点数
const int MERSI_BORESIGHT = 10;					//中分每通道10元
const int MERSI_CH_DEAL = 6;					//处理通道数
const int MERSI_CH_ALL = 8;                     //所有通道数
const int MERSI_CH_VIS_ALL = 5;					//可见光通道数(总)
const int MERSI_CH_VIS = 3;						//可见光通道数
const int MERSI_CH_IR = 3;						//红外通道数
const int MERSI_TIMEGAP = 667;			        //中分数据包间隔
const int MERSI_MAXDN = 4096;					//dn值最大数 2^12


/*中分定位定标*/
const int MERSI_GEO_BUF = 4;					//中分载荷定位定标需缓存的数量
const int MERSI_GR_GEO_BUF = 3;					//新网格定位定标需缓存的数量

/*1553B数据参数*/
const int B1553_FRAMELENGTH = 34;

/*新网格*/
const int MERSI_GR_TIMEGAP = 67;				//新网格时间间隔
const int MERSI_GR_SAMPLE = 1560;               //新网格单周期采样点
const double MERSI_GR_ANGLE = 50;               //新网格角度

/*中分重采样*/
const int MERSI_RESAM_BUF = 4;					//定位定标重采样需缓存的数量
const int MERSI_GR_RESAM_BUF = 30;				//新网格重采样需缓存的数量
const int MERSI_RESAM_MAXNUM = 5;				//重采样采样点存储数量

/*中分全球拼图*/
const int MERSI_CH_QQPT = 3;                    //全球拼图通道数
const int MERSI_QQPT_ROW = 2400;				//全球拼图行数
const int MERSI_QQPT_COL = 1200;				//全球拼图列数
const double MERSI_QQPT_GAP = 26.1799;			//全球拼图弧度间隔*10000(0.15/180 * PI * 10000)

/*中分快视图*/
const int MERSI_CH_VISQS = 3;                   //可见快视图通道数
const int MERSI_QS_ROW = 390;				    //快视图行数
const int MERSI_QS_COL = 800;				    //快视图列数

/*存储队列大小*/
const int MERSI_ORG_DEQUE_SIZE = 30;			//解包数据存储队列大小
const int MERSI_GEO_DEQUE_SIZE = 25;			//定位定标数据存储队列大小
const int MERSI_RESAM_DEQUE_SIZE = 120;			//重采样数据存储队列大小
const int MERSI_RESAM_QS_DEQUE_SIZE = 1000;		//重采样数据快视图存储队列大小

/*产品编号管理*/
const ushort Mersi_geoID[MERSI_CH_ALL] = { 7,8,9,0,0,10,11,12 };			//定位定标产品编号
const ushort Mersi_chID[MERSI_CH_ALL] = { 0x0147,0x0255,0x0365,0,0,0x0838,0x0910,0x1012 };     //通道编号
const ushort Mersi_resamID[MERSI_CH_ALL] = { 42,43,44,0,0,255,255,255 };    //重采样产品编号

/*--------------------上注数据格式---------------*/
struct VIEW_PARA
{
	float c_view[2][3][MERSI_BORESIGHT];

	VIEW_PARA()
	{
		for (int i = 0; i < 2; i++)
		{
			for (int j = 0; j < MERSI_BORESIGHT; j++)
			{
				for (int k = 0; k < 3; k++)
				{
					c_view[i][k][j] = 0;
				}
			}
		}
	}

	VIEW_PARA(float dview[][3][MERSI_BORESIGHT])
	{
		for (int i = 0; i < 2; i++)
		{
			for (int j = 0; j < MERSI_BORESIGHT; j++)
			{
				for (int k = 0; k < 3; k++)
				{
					c_view[i][k][j] = dview[i][k][j];
				}
			}
		}
	}

};

struct Calibratedata_VIS
{
	float c_si[2][MERSI_BORESIGHT][2];//斜率 截距

	Calibratedata_VIS()
	{
		for (int i = 0; i < 2; i++)
		{
			for (int j = 0; j < MERSI_BORESIGHT; j++)
			{
				for (int k = 0; k < 2; k++)
				{
					c_si[i][j][k] = 0;
				}
			}
		}
	}

	Calibratedata_VIS(float dsi[][MERSI_BORESIGHT][2])
	{
		for (int i = 0; i < 2; i++)
		{
			for (int j = 0; j < MERSI_BORESIGHT; j++)
			{
				for (int k = 0; k < 2; k++)
				{
					c_si[i][j][k] = dsi[i][j][k];
				}
			}
		}
	}
};

struct Calibratedata_IR
{
	float c_dij[5][2][3];//铂电阻参数 5个电阻 + 2面 + 3个参数
	float c_a0a2[2][MERSI_BORESIGHT][2];//非线性系数（内部定标）/增益 截距（外部定标） 2面 + 10通道 + 2个参数
	float c_Vc[2][MERSI_BORESIGHT];//中心波数 2面 + 10通道
	float c_A[2][MERSI_BORESIGHT][2];//有效温度转换 2面 + 10通道 + 2个参数

	Calibratedata_IR()
	{
		for (int i = 0; i < 5; i++)
		{
			for (int j = 0; j < 2; j++)
			{
				for (int k = 0; k < 3; k++)
				{
					c_dij[i][j][k] = 0;
				}
			}
		}
		for (int i = 0; i < 2; i++)
		{
			for (int j = 0; j < MERSI_BORESIGHT; j++)
			{
				c_Vc[i][j] = 0;
				for (int k = 0; k < 2; k++)
				{
					c_a0a2[i][j][k] = 0;
					c_A[i][j][k] = 0;
				}
			}
		}
	}

	Calibratedata_IR(float dij[][2][3], float a0a2[][MERSI_BORESIGHT][2], float Vc[][MERSI_BORESIGHT], float A[][MERSI_BORESIGHT][2])
	{
		for (int i = 0; i < 5; i++)
		{
			for (int j = 0; j < 2; j++)
			{
				for (int k = 0; k < 3; k++)
				{
					c_dij[i][j][k] = dij[i][j][k];
				}
			}
		}
		for (int i = 0; i < 2; i++)
		{
			for (int j = 0; j < MERSI_BORESIGHT; j++)
			{
				c_Vc[i][j] = Vc[i][j];
				for (int k = 0; k < 2; k++)
				{
					c_a0a2[i][j][k] = a0a2[i][j][k];
					c_A[i][j][k] = A[i][j][k];
				}
			}
		}
	}
};

struct MERSIUpload
{
	//是否启用高程
	bool demflag;
	//全球拼图升降轨选择
	ushort qqptlift;

	//安装矩阵
	float T_sc_inst[9];
	//对地扫描角度注入（弧度）
	double angle[MERSI_CH_ALL][2];                 //8通道
	//视轴系数
	VIEW_PARA view_para[MERSI_CH_ALL];             //8通道
	//是否外部定标
	bool excalibflag;
	//可见光通道定标系数
	Calibratedata_VIS vis_cb[MERSI_CH_VIS_ALL];    //5通道
	//红外通道定标系数
	Calibratedata_IR ir_cb[MERSI_CH_IR];        //3通道
};


/*--------------------解包数据格式---------------*/
struct PayloadData
{
	double Timetag;					//广播时间码，单位ms
	double FirstPointTimetag;       //首点时间码
	bool ABflag;                    //AB面标识 A 0 B 1
	ushort Black_tem[8];            //前5个值有效，因为是12bit一个值所以读偶数个解

	/*图像数据*/
	ushort Cold_ch[20*MERSI_BORESIGHT];
	ushort Black_ch[10*MERSI_BORESIGHT];
	ushort Camera_ch[MERSI_SAMPLE*MERSI_BORESIGHT];
};


//姿态数据包
struct AttitudeData
{
	double Timetag;					//姿态时间码
	double Phi;						//φ
	double Theta;					//θ
	double Psi;						//ψ
};

//GPS数据包
struct GPSData
{
	double Timetag;					//WGS84时间码
	double Px;						//x
	double Py;						//y
	double Pz;						//z
	double Vx;						//x
	double Vy;						//y
	double Vz;						//z
};

//原始数据解包
struct MERSIsrcData
{
	PayloadData camdata[MERSI_CH_DEAL];
	AttitudeData attdata;
	GPSData gpsdata;
};

#pragma pack(1)
/*--------------------定位定标过程数据格式---------------*/
//定位定标所需原始数据
struct MERSIData
{
	PayloadData camdata;
	AttitudeData attdata[MERSI_GEO_BUF];
	GPSData gpsdata[MERSI_GEO_BUF];
};

//只有xyz的定位定标数据
struct GeoXYZPoint
{
	double x;
	double y;
	double z;
	float dn;

	GeoXYZPoint()
	{
		x = 0;
		y = 0;
		z = 0;
		dn = 0;
	}

	GeoXYZPoint(double l_x, double l_y, double l_z, float l_dn)
	{
		x = SwapDouble(l_x);
		y = SwapDouble(l_y);
		z = SwapDouble(l_z);
		dn = SwapFloat(l_dn);
	}
};

//每个采样点定位用的辅助数据结构体
struct GeoAuxData
{
	double Timetag;					//时间码

	double Vx;						//Vx
	double Vy;						//Vy
	double Vz;						//Vz
	double Px;						//Px
	double Py;						//Py
	double Pz;						//Pz
	double Phi;						//φ
	double Theta;					//θ
	double Psi;						//ψ
};

//载荷每周期定位定标送到重采样队列数据
struct PayloadResampleGeoData
{
	double		Timetag;			//精准成像时刻
	GeoXYZPoint geo[MERSI_BORESIGHT][MERSI_SAMPLE];
};


/*--------------------定位定标结果数据格式---------------*/
//载荷包广播时间码
struct TimeFormat
{
	ushort			Timetag_day;		//day
	uint			Timetag_ms;         //0.1ms

	TimeFormat()
	{
		Timetag_day = 0;
		Timetag_ms = 0;
	}

	TimeFormat(ushort l_Timetag_day, uint l_Timetag_ms)
	{
		Timetag_day= SwapUShort(l_Timetag_day);
		Timetag_ms = SwapUInt(l_Timetag_ms);
	}
};


//只有经纬度的定位定标数据
struct GeoLonLatPoint
{
	short	lon;					//经度  -pi~pi(扩大10000倍)
	short	lat;					//纬度  -pi/2~pi/2
	float	dn;

	GeoLonLatPoint()
	{
		lon = 0;
		lat = 0;
		dn = 0;
	}

	GeoLonLatPoint(short l_lon, short l_lat, float l_dn)
	{
		lon = SwapUShort(l_lon);
		lat = SwapUShort(l_lat);
		dn = SwapFloat(l_dn);
	}
};

//只有经纬度
struct GeoLonLat
{
	short	lon;					//经度  -pi~pi(扩大10000倍)
	short	lat;					//纬度  -pi/2~pi/2

	GeoLonLat()
	{
		lon = 0;
		lat = 0;
	}

	GeoLonLat(short l_lon, short l_lat)
	{
		lon = SwapUShort(l_lon);
		lat = SwapUShort(l_lat);
	}
};

//定位定标——产品包格式
struct LocationPacketGeoData
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	ushort			Geo_Period;		    //生成周期
	uint			Pack_Length;		//产品包长
	ushort			Pack_Seque;			//产品包计数

	//产品子包
	TimeFormat		Timetag;			//广播时间码
	TimeFormat		FirstPointTime;     //首点成像时间
	GeoLonLat       FPGeo;              //首点经纬度  32byte

	/*图像数据*/
	GeoLonLatPoint	geo[MERSI_BORESIGHT][MERSI_SAMPLE];
	
	ushort          Check_sum;           //校验和
	uint            End_mark;            //结束符

	LocationPacketGeoData()
	{
		Product_Property = 0;
		Product_ID = 0;
		Payload_ID = 0;
		Payload_chID = 0;
		Geo_Period = 0;
		Pack_Length = 0;
		Pack_Seque = 0;
		Timetag = TimeFormat();
		FirstPointTime = TimeFormat();
		FPGeo = GeoLonLat();

		for (int i = 0; i < MERSI_BORESIGHT; i++)
		{
			for (int j = 0; j < MERSI_SAMPLE; j++)
			{
				geo[i][j] = GeoLonLatPoint();
			}
		}

		Check_sum = 0;
		End_mark = 0;
	}

	LocationPacketGeoData(ushort l_Product_Property, ushort l_Product_ID, ushort l_Payload_ID, ushort l_Payload_chID, ushort l_Geo_Period, uint l_Pack_Length, ushort l_Pack_Seque, TimeFormat l_Timetag, TimeFormat l_FirstPointTime, GeoLonLat l_FPGeo, GeoLonLatPoint l_geo[][MERSI_SAMPLE], ushort l_Check_sum, uint l_End_mark)
	{
		Product_Property = SwapUShort(l_Product_Property);
		Product_ID = SwapUShort(l_Product_ID);
		Payload_ID = SwapUShort(l_Payload_ID);
		Payload_chID = SwapUShort(l_Payload_chID);
		Geo_Period = SwapUShort(l_Geo_Period);
		Pack_Length = SwapUInt(l_Pack_Length);
		Pack_Seque = SwapUShort(l_Pack_Seque);
		Timetag = TimeFormat(l_Timetag.Timetag_day, l_Timetag.Timetag_ms);
		FirstPointTime = TimeFormat(l_FirstPointTime.Timetag_day, l_FirstPointTime.Timetag_ms);
		FPGeo = GeoLonLat(l_FPGeo.lon, l_FPGeo.lat);

		for (int i = 0; i < MERSI_BORESIGHT;i++)
		{
			for (int j = 0; j < MERSI_SAMPLE;j++)
			{
				geo[i][j] = GeoLonLatPoint(l_geo[i][j].lon, l_geo[i][j].lat, l_geo[i][j].dn);
			}
		}

		Check_sum = SwapUShort(l_Check_sum);
		End_mark = SwapUInt(l_End_mark);
	}
};


/*--------------------新网格数据格式-----------------------*/

//新网格-数据结构体
struct GRData
{
	double Timetag;					//单位ms
	GPSData	gpsdata[MERSI_GR_GEO_BUF];	//GPS数据
};

//新网格定位数据
struct GeoPoint
{
	double x;
	double y;
	double z;
	short lon;						//经度  -pi~pi（扩大10000倍）
	short lat;						//纬度  -pi/2~pi/2

	GeoPoint()
	{
		x = 0;
		y = 0;
		z = 0;
		lon = 0;
		lat = 0;
	}

	GeoPoint(double l_x, double l_y, double l_z, short l_lon, short l_lat)
	{
		x = SwapDouble(l_x);
		y = SwapDouble(l_y);
		z = SwapDouble(l_z);
		lon = SwapUShort(l_lon);
		lat = SwapUShort(l_lat);
	}
};

//新网格每周期定位送到重采样队列数据
struct GridResampleGeoData
{
	double		FirstPointTime;			//精准成像时刻
	GeoLonLat   FPGeo;              //首点经纬度  32byte
	GeoPoint	geo[MERSI_GR_SAMPLE];
};

//新网格——产品包格式
struct GRPacketGeoData
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	ushort			Geo_Period;		    //生成周期
	uint			Pack_Length;		//产品包长
	ushort			Pack_Seque;			//产品包计数

	//产品子包
	TimeFormat		FirstPointTime;     //首点成像时间
	GeoLonLat       FPGeo;              //首点经纬度  32byte
	GeoLonLat		geo[MERSI_SAMPLE];  //网格经纬度数据

	ushort          Check_sum;           //校验和
	uint            End_mark;            //结束符

	GRPacketGeoData()
	{
		Product_Property = 0;
		Product_ID = 0;
		Payload_ID = 0;
		Payload_chID = 0;
		Geo_Period = 0;
		Pack_Length = 0;
		Pack_Seque = 0;
		FirstPointTime = TimeFormat();
		FPGeo = GeoLonLat();

		for (int i = 0; i < MERSI_SAMPLE; i++)
		{
			geo[i] = GeoLonLat();
		}

		Check_sum = 0;
		End_mark = 0;
	}

	GRPacketGeoData(ushort l_Product_Property, ushort l_Product_ID, ushort l_Payload_ID, ushort l_Payload_chID, ushort l_Geo_Period, uint l_Pack_Length, ushort l_Pack_Seque, TimeFormat l_FirstPointTime, GeoLonLat l_FPGeo, GeoLonLat l_geo[], ushort l_Check_sum, uint l_End_mark)
	{
		Product_Property = SwapUShort(l_Product_Property);
		Product_ID = SwapUShort(l_Product_ID);
		Payload_ID = SwapUShort(l_Payload_ID);
		Payload_chID = SwapUShort(l_Payload_chID);
		Geo_Period = SwapUShort(l_Geo_Period);
		Pack_Length = SwapUInt(l_Pack_Length);
		Pack_Seque = SwapUShort(l_Pack_Seque);
		FirstPointTime = TimeFormat(l_FirstPointTime.Timetag_day, l_FirstPointTime.Timetag_ms);
		FPGeo = GeoLonLat(l_FPGeo.lon, l_FPGeo.lat);

		for (int i = 0; i < MERSI_SAMPLE; i++)
		{
			geo[i] = GeoLonLat(l_geo[i].lon, l_geo[i].lat);
		}

		Check_sum = SwapUShort(l_Check_sum);
		End_mark = SwapUInt(l_End_mark);
	}

};
/*--------------------重采样过程数据格式---------------*/

//新网格投影辅助计算平面
struct GridAuxData
{
	double x_Axis[3];
	double y_Axis[3];

	double x_Interval;
	double y_Interval[MERSI_GR_SAMPLE];

	double x_Min;
	double x_Max;
	double y_Min;
	double y_Max;
};


struct ResamplePoint
{
	uchar num = 0;									//计数器(2)
	GeoPoint geo_grid;								//新网格(28)
	GeoXYZPoint geo_ori[MERSI_RESAM_MAXNUM];		//载荷投影数(28*5)
													//填充位
	char fill[23];

	ResamplePoint()
	{
		num = 0;
		geo_grid = GeoPoint();
		for (int i = 0; i < MERSI_RESAM_MAXNUM; i++)
		{
			geo_ori[i] = GeoXYZPoint();
		}

		for (int i = 0; i < 23; i++)
		{
			fill[i] = 0x5A;
		}
	}

	ResamplePoint(uchar l_num, GeoPoint l_geo_grid, GeoXYZPoint l_geo_ori[])
	{
		num = l_num;
		geo_grid = GeoPoint(l_geo_grid.x, l_geo_grid.y, l_geo_grid.z, l_geo_grid.lon, l_geo_grid.lat);
		for (int i = 0; i < MERSI_RESAM_MAXNUM; i++)
		{
			geo_ori[i] = GeoXYZPoint(l_geo_ori[i].x, l_geo_ori[i].y, l_geo_ori[i].z, l_geo_ori[i].dn);
		}

		for (int i = 0; i < 23; i++)
		{
			fill[i] = 0x5A;
		}
	}
};

//重采样每周期投影数据（送走的数据，只看这个）
struct ResamplePacketGeoData
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	ushort			Geo_Period;		    //生成周期
	uint			Pack_Length;		//产品包长
	ushort			Pack_Seque;			//产品包计数

	TimeFormat		FirstPointTime;     //首点成像时间
	GeoLonLat       FPGeo;              //首点经纬度  32byte
	ushort          MeshScalingFactor;  //网格缩放因子

										//填充位
	char            Fill1[36];

	//投影结构
	ResamplePoint resam[MERSI_GR_SAMPLE];

	//填充位
	char            Fill2[58];

	ushort          Check_sum;           //校验和
	uint            End_mark;            //结束符

	ResamplePacketGeoData()
	{
		Product_Property = 0;
		Product_ID = 0;
		Payload_ID = 0;
		Payload_chID = 0;
		Geo_Period = 0;
		Pack_Length = 0;
		Pack_Seque = 0;
		FirstPointTime = TimeFormat();
		FPGeo = GeoLonLat();
		MeshScalingFactor = 0;

		for (int i = 0; i < 36; i++)
		{
			Fill1[i] = 0x00;
		}

		for (int i = 0; i < MERSI_GR_SAMPLE; i++)
		{
			resam[i] = ResamplePoint();
		}

		for (int i = 0; i < 58; i++)
		{
			Fill2[i] = 0xFF;
		}

		Check_sum = 0;
		End_mark = 0;
	}

	ResamplePacketGeoData(ushort l_Product_Property, ushort l_Product_ID, ushort l_Payload_ID, ushort l_Payload_chID, ushort l_Geo_Period, uint l_Pack_Length, ushort l_Pack_Seque, TimeFormat l_FirstPointTime, GeoLonLat l_FPGeo, ushort l_MeshScalingFactor, ResamplePoint l_resam[], ushort l_Check_sum, uint l_End_mark)
	{
		Product_Property = SwapUShort(l_Product_Property);
		Product_ID = SwapUShort(l_Product_ID);
		Payload_ID = SwapUShort(l_Payload_ID);
		Payload_chID = SwapUShort(l_Payload_chID);
		Geo_Period = SwapUShort(l_Geo_Period);
		Pack_Length = SwapUInt(l_Pack_Length);
		Pack_Seque = SwapUShort(l_Pack_Seque);
		FirstPointTime = TimeFormat(l_FirstPointTime.Timetag_day, l_FirstPointTime.Timetag_ms);
		FPGeo = GeoLonLat(l_FPGeo.lon, l_FPGeo.lat);
		MeshScalingFactor = SwapUShort(l_MeshScalingFactor);

		for (int i = 0; i < 36; i++)
		{
			Fill1[i] = 0x00;
		}

		for (int i = 0; i < MERSI_GR_SAMPLE; i++)
		{
			resam[i] = ResamplePoint(l_resam[i].num, l_resam[i].geo_grid, l_resam[i].geo_ori);
		}

		for (int i = 0; i < 58; i++)
		{
			Fill2[i] = 0xFF;
		}

		Check_sum = SwapUShort(l_Check_sum);
		End_mark = SwapUInt(l_End_mark);
	}
};

//重采样每周期预处理下传的数据（FPGA完成）
struct ResampleResultGeoData
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	ushort			Geo_Period;		    //生成周期
	uint			Pack_Length;		//产品包长
	ushort			Pack_Seque;			//产品包计数

	TimeFormat		FirstPointTime;     //首点成像时间
	GeoLonLat       FPGeo;              //首点经纬度  32byte
	ushort          MeshScalingFactor;  //网格缩放因子
	GeoLonLatPoint  resam_grid[MERSI_GR_SAMPLE];//重采样数据

	ushort          Check_sum;           //校验和
	uint            End_mark;            //结束符

	ResampleResultGeoData()
	{
		Product_Property = 0;
		Product_ID = 0;
		Payload_ID = 0;
		Payload_chID = 0;
		Geo_Period = 0;
		Pack_Length = 0;
		Pack_Seque = 0;
		FirstPointTime = TimeFormat();
		FPGeo = GeoLonLat();
		MeshScalingFactor = 0;

		for (int i = 0; i < MERSI_GR_SAMPLE; i++)
		{
			resam_grid[i] = GeoLonLatPoint();
		}

		Check_sum = 0;
		End_mark = 0;
	}

	ResampleResultGeoData(ushort l_Product_Property, ushort l_Product_ID, ushort l_Payload_ID, ushort l_Payload_chID, ushort l_Geo_Period, uint l_Pack_Length, ushort l_Pack_Seque, TimeFormat l_FirstPointTime, GeoLonLat l_FPGeo, ushort l_MeshScalingFactor, GeoLonLatPoint  l_resam_grid[], ushort l_Check_sum, uint l_End_mark)
	{
		Product_Property = SwapUShort(l_Product_Property);
		Product_ID = SwapUShort(l_Product_ID);
		Payload_ID = SwapUShort(l_Payload_ID);
		Payload_chID = SwapUShort(l_Payload_chID);
		Geo_Period = SwapUShort(l_Geo_Period);
		Pack_Length = SwapUInt(l_Pack_Length);
		Pack_Seque = SwapUShort(l_Pack_Seque);
		FirstPointTime = TimeFormat(l_FirstPointTime.Timetag_day, l_FirstPointTime.Timetag_ms);
		FPGeo = GeoLonLat(l_FPGeo.lon, l_FPGeo.lat);
		MeshScalingFactor = SwapUShort(l_MeshScalingFactor);

		for (int i = 0; i < MERSI_GR_SAMPLE; i++)
		{
			resam_grid[i] = GeoLonLatPoint(l_resam_grid[i].lon, l_resam_grid[i].lat, l_resam_grid[i].dn);
		}

		Check_sum = SwapUShort(l_Check_sum);
		End_mark = SwapUInt(l_End_mark);
	}
};

/*--------------------全球拼图数据格式---------------*/
//全球拼图计算中间包
struct QQPTPacketGeoData1
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	uint			Pack_Seque;			//产品包计数
	
	//全球拼图子包
	short			Lat_data;			//纬度信息
	TimeFormat		Timetag;			//最新拼图时间
	ushort          Zitu_ID;            //子图编号
	ushort          Update_num;         //本次更新点数
	GeoLonLatPoint  qqpt_add[MERSI_GR_SAMPLE];

	uint            End_mark;           //结束符

	QQPTPacketGeoData1()
	{
		Product_Property = 0;
		Product_ID = 0;
		Payload_ID = 0;
		Payload_chID = 0;
		Pack_Seque = 0;

		Lat_data = 0;
		Timetag = TimeFormat();
		Zitu_ID = 0;
		Update_num = 0;
		for (int i = 0; i < MERSI_GR_SAMPLE; i++)
		{
			qqpt_add[i] = GeoLonLatPoint();
		}

		End_mark = 0;
	}

	QQPTPacketGeoData1(ushort l_Product_Property, ushort l_Product_ID, ushort l_Payload_ID, ushort l_Payload_chID, uint l_Pack_Seque, short l_Lat_data, TimeFormat l_Timetag, ushort l_Zitu_ID, ushort l_Update_num, GeoLonLatPoint l_qqpt_add[], uint l_End_mark)
	{
		Product_Property = SwapUShort(l_Product_Property);
		Product_ID = SwapUShort(l_Product_ID);
		Payload_ID = SwapUShort(l_Payload_ID);
		Payload_chID = SwapUShort(l_Payload_chID);
		Pack_Seque = SwapUInt(l_Pack_Seque);

		Lat_data = SwapUShort(l_Lat_data);
		Timetag = TimeFormat(l_Timetag.Timetag_day, l_Timetag.Timetag_ms);
		Zitu_ID = SwapUShort(l_Zitu_ID);
		Update_num = SwapUShort(l_Update_num);
		for (int i = 0; i < MERSI_GR_SAMPLE; i++)
		{
			qqpt_add[i] = GeoLonLatPoint(l_qqpt_add[i].lon, l_qqpt_add[i].lat, l_qqpt_add[i].dn);
		}

		End_mark = SwapUInt(l_End_mark);
	}
};

//全球拼图计算结果
struct QQPTPacketGeoData2
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	ushort			Geo_Period;		    //生成周期
	uint			Pack_Length;		//产品包长
	ushort			Pack_Seque;			//产品包计数

	//全球拼图子包
	ushort			PTMode;				//拼图方式
	TimeFormat		Timetag;			//最新拼图时间
	float           qqpt[MERSI_CH_QQPT][MERSI_QQPT_COL][MERSI_QQPT_ROW];

	ushort          Check_sum;           //校验和
	uint            End_mark;            //结束符

	QQPTPacketGeoData2()
	{
		Product_Property = 0;
		Product_ID = 0;
		Payload_ID = 0;
		Payload_chID = 0;
		Geo_Period = 0;
		Pack_Length = 0;
		Pack_Seque = 0;

		PTMode = 0;
		Timetag = TimeFormat();

		for (int i = 0; i < MERSI_CH_QQPT; i++)
		{
			for (int j = 0; j < MERSI_QQPT_COL; j++)
			{
				for (int k = 0; k < MERSI_QQPT_ROW; k++)
				{
					qqpt[i][j][k] = 0;
				}
			}
		}

		Check_sum = 0;
		End_mark = 0;
	}

	QQPTPacketGeoData2(ushort l_Product_Property, ushort l_Product_ID, ushort l_Payload_ID, ushort l_Payload_chID, ushort l_Geo_Period, uint l_Pack_Length, ushort l_Pack_Seque, ushort l_PTMode, TimeFormat l_Timetag, float l_qqpt[][MERSI_QQPT_COL][MERSI_QQPT_ROW], ushort l_Check_sum, uint l_End_mark)
	{
		Product_Property = SwapUShort(l_Product_Property);
		Product_ID = SwapUShort(l_Product_ID);
		Payload_ID = SwapUShort(l_Payload_ID);
		Payload_chID = SwapUShort(l_Payload_chID);
		Geo_Period = SwapUShort(l_Geo_Period);
		Pack_Length = SwapUInt(l_Pack_Length);
		Pack_Seque = SwapUShort(l_Pack_Seque);

		PTMode = SwapUShort(l_PTMode);
		Timetag = TimeFormat(l_Timetag.Timetag_day, l_Timetag.Timetag_ms);

		for (int i = 0; i < MERSI_CH_QQPT; i++)
		{
			for (int j = 0; j < MERSI_QQPT_COL; j++)
			{
				for (int k = 0; k < MERSI_QQPT_ROW; k++)
				{
					qqpt[i][j][k] = SwapFloat(l_qqpt[i][j][k]);
				}
			}
		}

		Check_sum = SwapUShort(l_Check_sum);
		End_mark = SwapUInt(l_End_mark);
	}
};

//可见快视图计算结果
struct VISQSeePacketGeoData
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	ushort			Geo_Period;		    //生成周期
	uint			Pack_Length;		//产品包长
	ushort			Pack_Seque;			//产品包计数

	//可见快视图子包
	TimeFormat		FTimetag;			//首行时间
	TimeFormat		LTimetag;			//末行时间
	uint			Rowlength;			//行长度
	uint			Collength;			//列长度
	ushort          JPEGrar;            //压缩版本
	short           VisQS[MERSI_CH_VISQS][MERSI_QS_COL][MERSI_QS_ROW];//图像
	short           VisLonLat[2][MERSI_QS_COL][MERSI_QS_ROW];//经纬度

	ushort          Check_sum;           //校验和
	uint            End_mark;            //结束符
};


//红外快视图计算结果
struct IRQSeePacketGeoData
{
	ushort			Product_Property;	//产品属性
	ushort			Product_ID;			//产品编号
	ushort			Payload_ID;			//载荷编号
	ushort			Payload_chID;		//通道编号
	ushort			Geo_Period;		    //生成周期
	uint			Pack_Length;		//产品包长
	ushort			Pack_Seque;			//产品包计数

	//红外快视图子包
	TimeFormat		FTimetag;			//首行时间
	TimeFormat		LTimetag;			//末行时间
	uint			Rowlength;			//行长度
	uint			Collength;			//列长度
	ushort          JPEGrar;            //压缩版本
	short           IrQS[MERSI_QS_COL][MERSI_QS_ROW];//图像
	short           IrLonLat[2][MERSI_QS_COL][MERSI_QS_ROW];//经纬度

	ushort          Check_sum;           //校验和
	uint            End_mark;            //结束符
};

/*--------------------下传遥测数据格式---------------*/
struct GeoTelemete
{
	uchar   RecieveCount;			//接收包计数
	uchar   CacheCount;             //缓存包数
	uchar   AttitudeDequeLength;	//姿态数据队列长度
	uchar   GPSDequeLength;			//GPS数据队列长度
	uchar   OrbitDequeLength;       //轨道数据队列长度
	uchar   GeoOverCount;			//完成计数
	uchar	GeoOnceTime;			//单次耗时
	uchar   SendCount;              //发送包计数
};

struct ResamTelemete
{
	uchar	PayLoadDequeLength;		//载荷定位定标队列长度
	uchar	GridDequeLength;		//新网格定位队列长度
	uchar	ResamOverCount;			//投影完成数
	uchar	ResamOnceTime;			//投影单次耗时
	ushort	SendCount;		        //发送包计数
	float   TimeTag;                //头部时间
};


//下传遥测信息
struct TelemetePacket//256
{
	//路由板反熔丝FPGA
	uchar routing_AX2000[43];
	//路由板K7 FPGA
	uchar routing_K7[58];
	
	//处理板1DSP
	uchar dsp_Status;
	uchar dsp_Temperature;
	uchar mersi_IRcalibMode;
	uchar mersi_DEMEnable;
	
	
	/*算法提供*/
	//dsp定位定标遥测
	GeoTelemete grgeo,mersigeo;
	//dsp投影遥测
	ResamTelemete mersiresam1, mersiresam2;
	/*算法提供*/

	//处理板2 ZYNQ1 PS
	//zynq1定位定标遥测
	GeoTelemete mwrigeo, pmrkugeo, pmrkageo;
	//zynq1投影遥测
	ResamTelemete mwriresam1, mwriresam2, pmrkaresam, pmrkuresam;
	uchar zynq1_Temperature;
	uchar mwri_DEMEnable;
	uchar pmw_DEMEnable;
	uchar zynq1_Status;

	//处理板1 V7和ZYNQ1 PL
	uchar v7_zynq1[15];
	//处理板 zynq2
	uchar zynq2[9];
	//智能板 zynq3
	uchar zynq3[3];
	//智能板 AGX
	uchar AGX[20];
};

#pragma pack

//队列
template<typename Type, uint DequeSize>
class deque
{
private:
	int _size;
	int _maxsize;
	int _front;
	int _rear;
	Type _pQue[DequeSize];
public:
	deque()
	{
		_maxsize = DequeSize;
		_front = 0;
		_rear = 0;
		_size = 0;
		memset(_pQue, 0, _maxsize*sizeof(Type));
	}
	void clear()
	{
		_maxsize = DequeSize;
		_front = 0;
		_rear = 0;
		_size = 0;
		memset(_pQue, 0, _maxsize*sizeof(Type));
	}
	deque(const deque &que)
	{
		for (int i = que._front; i != que._rear; i = (i + 1) % que._maxsize)
		{
			_pQue[i] = que._pQue[i];
		}
		_front = que._front;
		_rear = que._rear;
		_size = que._size;
		_maxsize = que._maxsize;
	}
	deque &operator=(const deque &que)
	{
		if (this == &que)
			return *this;

		for (int i = que._front; i != que._rear; i = (i + 1) % que._maxsize)
		{
			_pQue[i] = que._pQue[i];
		}
		_front = que._front;
		_rear = que._rear;
		_size = que._size;
		_maxsize = que._maxsize;
		return *this;
	}

	void push_back(const Type &val)
	{	// insert element at end
		_pQue[_rear] = val;
		_rear = (_rear + 1) % _maxsize;

		//队满
		if (_rear == _front)
		{
			_front = (_front + 1) % _maxsize;
		}

		_size = (_rear - _front + _maxsize) % _maxsize;
	}
	void pop_front()
	{	// erase element at beginning
		if (_rear != _front)
			_front = (_front + 1) % _maxsize;

		_size = (_rear - _front + _maxsize) % _maxsize;
	}
	Type &front()
	{	// return first element of mutable sequence
		return  _pQue[_front];
	}
	const Type &front()const
	{	// return first element of mutable sequence
		return  _pQue[_front];
	}
	Type &back()
	{	// return last element of mutable sequence
		return _pQue[(_rear - 1 + _maxsize) % _maxsize];
	}
	const Type &back()const
	{	// return last element of mutable sequence
		return _pQue[(_rear - 1 + _maxsize) % _maxsize];
	}
	int size()const
	{	// return length of sequence
		return _size;// (_rear - _front + _maxsize) % _maxsize;
	}
	int maxsize()const
	{
		return _maxsize - 1;
	}
	bool empty()const
	{	// return true if length equal 0
		return _size == 0;
	}
	Type &operator[](unsigned int i)
	{
		return _pQue[(_front + i) % _maxsize];
	}
	const Type &operator[](unsigned int i)const
	{
		return _pQue[(_front + i) % _maxsize];
	}
};


/*解包通用函数*/
//两字节A,B合并为ushort
#define mix2(A,B) ((((A) & 0x00ff) << 8) + ((B) & 0x00ff))
#define mix3(A,B,C) ((((((A) & 0x00ff) << 8) + ((B) & 0x00ff))<<8)+((C) & 0x00ff))
#define mix4(A,B,C,D) ((mix2(A,B)<<16)+mix2(C,D)) 
#define mix6(A,B,C,D,E,F) ((mix3(A,B,C)<<24)+mix3(D,E,F)) 
void three2two(ushort *a, ushort *b, ushort *c);
TimeFormat timeformatexchange(double timetag);
double timeformatedchange(ushort Timetag_day, uint Timetag_ms);
ushort sum2Bytes(const void *structPtr, size_t structSize);
/*定位定标通用函数*/
/******************************************
向量归一化
double *arr			归一化向量
int nlen			向量长度
*******************************************/
template<class T>
bool VecotrNorm(const T *arr, T *arr2, int nlen)
{
	T dmod;
	int i;
	dmod = 0.0;
	if (arr == NULL)return false;
	for (i = 0; i < nlen; i++)
	{
		dmod += arr[i] * arr[i];
	}
	dmod = sqrt(dmod);
	if (dmod == 0.0)return false;
	for (i = 0; i < nlen; i++)
	{
		arr2[i] = arr[i] / dmod;
	}
	return true;
}


/******************************************
三长度向量叉乘
const double vec1[3]			左向量
const double vec2[3]			右向量
double *src						叉乘结果
*******************************************/
template<class T>
void Cross3(const T vec1[3], const T vec2[3], T *src)
{
	src[0] = vec1[1] * vec2[2] - vec1[2] * vec2[1];
	src[1] = vec1[2] * vec2[0] - vec1[0] * vec2[2];
	src[2] = vec1[0] * vec2[1] - vec1[1] * vec2[0];
}

void Matrix_Multi(const float srcA[], int rowA, int colA, const float srcB[], int rowB, int colB, float resC[]);
bool Linear_Interp(const double basedata[][3], const double basetime[], const double restime, int len, double resdata[3]);

/*定位定标*/
void orb2sc(float Att[3], float T_orb_sc[9]);
void getTx(float view_roti, float Tx[9]);
void ecr2orb(double targetTime, float pecr[3], float vecr[3], float T_ecr_orb[9]);
void CalGeoMulti(const float T_ecr_x[], const float Tview[], float uori[]);

/*重采样*/
GridAuxData CalGridAuxData(const GeoPoint *grid, int grid_row, int grid_col);
int Upper_bound(const double dsrc[], int size, double key);


