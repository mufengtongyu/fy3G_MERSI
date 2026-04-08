#include "GeoFunction.h"
#include <stdint.h>
#include <stdio.h>

/*---------------------------小端转大端函数-------------------------------*/
// ushort (uint16_t) 小端转大端
uint16_t SwapUShort(uint16_t val) {
	return (val >> 8) | (val << 8);
}

// uint (uint32_t) 小端转大端
uint32_t SwapUInt(uint32_t val) {
	return ((val >> 24) & 0x000000FF) |
		((val << 8) & 0x00FF0000) |
		((val >> 8) & 0x0000FF00) |
		((val << 24) & 0xFF000000);
}

// float 小端转大端
float SwapFloat(float val) {
	union {
		uint32_t i;
		float f;
	} tmp;
	tmp.f = val;
	tmp.i = SwapUInt(tmp.i);
	return tmp.f;
}

// double 小端转大端
double SwapDouble(double val) {
	union {
		uint64_t i;
		double d;
	} tmp;
	tmp.d = val;
	// 需要将64位的整数分成两个32位整数来交换，因为标准C语言不直接支持64位整数的位操作
	tmp.i = (tmp.i >> 32) | (tmp.i << 32);
	tmp.i = ((tmp.i >> 24) & 0x00000000FFFFFFFF) |
		((tmp.i << 8) & 0x00FF000000000000) |
		((tmp.i >> 8) & 0x0000FF0000000000) |
		((tmp.i << 24) & 0xFF00000000000000);
	return tmp.d;
}


/*---------------------------通用函数-------------------------------*/
/******************************************
12bit转16bit，即0xAB 0xCD 0xEF转成0x0ABC 0x0DEF
unsigned short*a                第一个数
unsigned short*b                第二个数
unsigned short*c                第三个数
*******************************************/
void three2two(ushort *a, ushort *b, ushort *c)
{
	ushort aa, bb;
	aa = ((*a & 0x00ff) << 4) + ((*b & 0x00f0) >> 4);
	bb = ((*b & 0x000f) << 8) + (*c & 0x00ff);

	*a = aa;
	*b = bb;
	return;
}

/******************************************
时间格式转换
double timetag                输入 ms
TimeFormat timef              输出 day+0.1ms
*******************************************/
TimeFormat timeformatexchange(double timetag)
{
	TimeFormat timef;
	timef.Timetag_day = (int)(timetag / 86400000);
	timef.Timetag_ms = (int)((timetag - timef.Timetag_day * 86400000.0) * 10);
	return timef;
}

/******************************************
时间格式转换
TimeFormat timef              输入 day+0.1ms
double timetag                输出 ms
*******************************************/
double timeformatedchange(ushort Timetag_day, uint Timetag_ms)
{
	double timed = (double)Timetag_day * 86400000.0 + (double)Timetag_ms / 10.0;
	return timed;
}

/******************************************
辅助数据插值
const double basedata[][3]		基准数据
const double basetime[]			基准数据时间
const double restime			插值时间
int len							长度
double resdata[]				插值结果
*******************************************/
bool Linear_Interp(const double basedata[][3], const double basetime[], const double restime, int len, double resdata[3])
{
	for (int i = 0; i < len - 1; i++)
	{
		if (restime >= basetime[i] && restime < basetime[i + 1])
		{
			double dbase = (double)(basetime[i + 1] - basetime[i]) / (double)(restime - basetime[i]);

			resdata[0] = (double)(basedata[i + 1][0] - basedata[i][0]) / dbase + basedata[i][0];
			resdata[1] = (double)(basedata[i + 1][1] - basedata[i][1]) / dbase + basedata[i][1];
			resdata[2] = (double)(basedata[i + 1][2] - basedata[i][2]) / dbase + basedata[i][2];

			return true;
		}
	}
	return false;
}

/******************************************
double矩阵相乘1维数组
const float srcA[]			左矩阵
int rowA					左矩阵行
int colA					左矩阵列
const float srcB[]			右矩阵
int rowB					右矩阵行
int colB					右矩阵列
float resC[] 				结果矩阵
*******************************************/
void Matrix_Multi(const float srcA[], int rowA, int colA, const float srcB[], int rowB, int colB, float resC[])
{
	/*实测发现ipj的排序速度优于ijp*/

	int i, j, p;
	if (colA != rowB)return;

	//矩阵相乘
	for (i = 0; i < rowA; ++i)
	{
		for (j = 0; j < colB; ++j)
		{
			resC[i*colB + j] = 0;
			for (p = 0; p < colA; ++p)
			{
				resC[i*colB + j] += srcA[i*colA + p] * srcB[p*colB + j];
			}
		}
	}
}

/******************************************
校验和计算
double timetag                输入 ms
TimeFormat timef              输出 day+0.1ms
*******************************************/
ushort sum2Bytes(const void *structPtr, size_t structSize)
{
	ushort sum = 0;
	const unsigned char *ptr = (const unsigned char*)structPtr;

	for (size_t i = 0; i < structSize; i += 2)
	{
		if (i + 1 < structSize)
		{
			sum += (ptr[i] << 8) | ptr[i + 1];
		}
		else//如果结构体是奇数
		{
			sum += ptr[i];
		}
	}
	return sum;

}

/*---------------------------定位定标函数-------------------------------*/
//获取第i个采样点的卫星本体系至卫星轨道系的转换矩阵
//Psi Phi Theta
void orb2sc(float Att[3], float T_orb_sc[9])
{
	/*******************T_orb_sc计算过程(卫星本体系至卫星轨道系的转换矩阵)*******************/

	// |cos(yaw) -sin(yaw) 0|	|1		0			0   |	|cos(pitch)  0  sin(pitch)|
	// |sin(yaw)  cos(yaw) 0| * |0  cos(roll) -sin(roll)| * |	  0		 1		0	  |
	// |   0		  0	   1|   |0	sin(roll)  cos(roll)|	|-sin(pitch) 0  cos(pitch)|

	/*******************T_orb_sc计算过程(卫星本体系至卫星轨道系的转换矩阵)*******************/

	double cosYaw = cos(Att[0]), sinYaw = sin(Att[0]);
	double cosRoll = cos(Att[1]), sinRoll = sin(Att[1]);
	double cosPitch = cos(Att[2]), sinPitch = sin(Att[2]);


	T_orb_sc[0] = cosYaw*cosPitch - sinYaw*sinRoll*sinPitch;
	T_orb_sc[1] = 0 - sinYaw*cosRoll;
	T_orb_sc[2] = cosYaw*sinPitch + sinYaw*sinRoll*cosPitch;
	T_orb_sc[3] = sinYaw*cosPitch + cosYaw*sinRoll*sinPitch;
	T_orb_sc[4] = cosYaw*cosRoll;
	T_orb_sc[5] = sinYaw*sinPitch - cosYaw *sinRoll*cosPitch;
	T_orb_sc[6] = 0 - sinPitch*cosRoll;
	T_orb_sc[7] = sinRoll;
	T_orb_sc[8] = cosRoll*cosPitch;

}

void getTx(float view_roti, float Tx[9])
{
	/*****************Tx计算过程**************************************************************/
	// |  1		         0	                  0         |
	// |  0        cos(view_rot(i))    -sin(view_rot(i))|
	// |  0		   sin(view_rot(i))     cos(view_rot(i))|
	/*****************Tz计算过程*************************************************************/

	Tx[0] = 1;
	Tx[1] = 0;
	Tx[2] = 0;
	Tx[3] = 0;
	Tx[4] = cos(view_roti);
	Tx[5] = -sin(view_roti);
	Tx[6] = 0;
	Tx[7] = sin(view_roti);
	Tx[8] = cos(view_roti);
}

//获取第i个采样点的卫星轨道系至J2000地心惯性系的转换矩阵
void ecr2orb(double targetTime, float pecr[3], float vecr[3], float T_ecr_orb[9])
{
	/*****************Tecr_orb计算过程(卫星轨道系至J2000地心惯性系的转换矩阵)*****************/
	float vi[3];
	float we;
	float ex[3], ey[3], ez[3];
	float hvector[3];

	//we = 7.29211585530487*pow(10.0, -5) + 1.359742046605365*pow(10.0, -27) * targetTime;
	we = 879000.0513367 / 36525 / 86400 * 15 * PI / 180;
	we += 0.093104 / 3600 * 2 * 15 / 180 * PI / 36525 / 86400 / 36525 / 86400 * targetTime / 1000;
	vi[0] = vecr[0] - we*pecr[1];
	vi[1] = vecr[1] + we*pecr[0];
	vi[2] = vecr[2];
	Cross3(pecr, vi, hvector);
	VecotrNorm(pecr, ez, 3);
	VecotrNorm(hvector, ey, 3);
	Cross3(ey, ez, ex);
	T_ecr_orb[0] = ex[0];
	T_ecr_orb[1] = 0 - ey[0];
	T_ecr_orb[2] = 0 - ez[0];
	T_ecr_orb[3] = ex[1];
	T_ecr_orb[4] = 0 - ey[1];
	T_ecr_orb[5] = 0 - ez[1];
	T_ecr_orb[6] = ex[2];
	T_ecr_orb[7] = 0 - ey[2];
	T_ecr_orb[8] = 0 - ez[2];
}


/*---------------------------新网格函数-------------------------------*/
void CalGeoMulti(const float T_ecr_x[], const float Tview[], float uori[])
{
	Matrix_Multi(T_ecr_x, 3, 3, Tview, 3, 1, uori);
}


/*---------------------------重采样函数-------------------------------*/
//二分法查找
int Upper_bound(const double dsrc[], int size, double key)
{
	int first = 0, len = size / 2;

	if (key >= dsrc[len])
		first = size / 2;

	int half, middle;
	while (len > 0)
	{
		half = len >> 1;
		middle = first + half;
		if (dsrc[middle] > key)     //中位数大于key,在包含last的左半边序列中查找。
			len = half;
		else
		{
			first = middle + 1;    //中位数小于等于key,在右半边序列中查找。
			len = len - half - 1;
		}
	}
	return first;
}


//计算原始网格数据投影到新网格坐标中所需要的辅助数据，每N周期计算一次
GridAuxData CalGridAuxData(const GeoPoint *grid, int grid_row, int grid_col)
{
	GridAuxData auxdata = {};

	//计算xy方向向量

	//获取网格中心点坐标xyz
	int index = (grid_row - 1) / 2 * grid_col + (grid_col - 1) / 2;
	double origin[3] =
	{
		grid[index].x,
		grid[index].y,
		grid[index].z
	};

	double z_Axis[3];
	VecotrNorm(origin, z_Axis, 3);

	index = (grid_row - 1) / 2 * grid_col + 0;
	double xtem1[3] =
	{
		grid[index].x - origin[0],
		grid[index].y - origin[1],
		grid[index].z - origin[2]
	};

	index = (grid_row - 1) / 2 * grid_col + grid_col - 1;
	double xtem2[3] =
	{
		grid[index].x - origin[0],
		grid[index].y - origin[1],
		grid[index].z - origin[2]
	};
	Cross3(xtem1, xtem2, auxdata.x_Axis);
	VecotrNorm(auxdata.x_Axis, auxdata.x_Axis, 3);
	Cross3(z_Axis, auxdata.x_Axis, auxdata.y_Axis);


	//计算xy方向的间距
	auxdata.x_Interval = 0;

	double x1, x2;
	double tem[3];

	index = (grid_col - 1) / 2;
	tem[0] = grid[index].x;
	tem[1] = grid[index].y;
	tem[2] = grid[index].z;
	x1 = tem[0] * auxdata.x_Axis[0] + tem[1] * auxdata.x_Axis[1] + tem[2] * auxdata.x_Axis[2];

	for (int i = 1; i < grid_row; i++)
	{
		index = i*grid_col + (grid_col - 1) / 2;
		tem[0] = grid[index].x;
		tem[1] = grid[index].y;
		tem[2] = grid[index].z;
		x2 = tem[0] * auxdata.x_Axis[0] + tem[1] * auxdata.x_Axis[1] + tem[2] * auxdata.x_Axis[2];

		auxdata.x_Interval += x2 - x1;
		x1 = x2;
	}
	auxdata.x_Interval /= grid_row - 1;

	for (int j = 0; j < grid_col; j++)
	{
		index = (grid_row - 1) / 2 * grid_col + j;
		tem[0] = grid[index].x;
		tem[1] = grid[index].y;
		tem[2] = grid[index].z;
		auxdata.y_Interval[j] = tem[0] * auxdata.y_Axis[0] + tem[1] * auxdata.y_Axis[1] + tem[2] * auxdata.y_Axis[2];
	}

	//计算边界位置
	if (auxdata.x_Interval<0)
		auxdata.x_Interval = -auxdata.x_Interval;
	auxdata.x_Min = auxdata.x_Interval*(-grid_row / 2 - 1.3f);
	auxdata.x_Max = -auxdata.x_Min;
	auxdata.y_Min = auxdata.y_Interval[0] - (auxdata.y_Interval[1] - auxdata.y_Interval[0])*1.3f;
	auxdata.y_Max = auxdata.y_Interval[grid_col - 1] + (auxdata.y_Interval[grid_col - 1] - auxdata.y_Interval[grid_col - 2])*1.3f;

	return auxdata;
}
