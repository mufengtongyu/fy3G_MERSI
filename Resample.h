#pragma once
#include "GeoFunction.h"

//投影算法
void GeoDataAlign(const PayloadResampleGeoData ori[], const GridAuxData auxdata, ResamplePacketGeoData *resampack)
{
	int M = 0, N = 0;
	double xtemp, ytemp;

	//循环处理原始载荷数据
	for (int k = 0; k < MERSI_RESAM_BUF; k++)
	{
		for (int j = 0; j < MERSI_SAMPLE; j++)
		{
			for (int i = 0; i < MERSI_BORESIGHT; i++)
			{
				double tem[3] = { ori[k].geo[i][j].x, ori[k].geo[i][j].y, ori[k].geo[i][j].z };
				xtemp = tem[0] * auxdata.x_Axis[0] + tem[1] * auxdata.x_Axis[1] + tem[2] * auxdata.x_Axis[2];
				ytemp = tem[0] * auxdata.y_Axis[0] + tem[1] * auxdata.y_Axis[1] + tem[2] * auxdata.y_Axis[2];

				if (xtemp <= auxdata.x_Min || xtemp >= auxdata.x_Max || ytemp <= auxdata.y_Min || ytemp >= auxdata.y_Max)
					continue;

				M = (int)(xtemp / auxdata.x_Interval + MERSI_GR_RESAM_BUF / 2 + 0.5);	//行
				N = Upper_bound(auxdata.y_Interval, MERSI_GR_SAMPLE, ytemp);		//列

				for (int a = M - 2; a < M; a++)
				{
					for (int b = N - 1; b <= N; b++)
					{
						if (a >= 0 && a < MERSI_GR_RESAM_BUF && b >= 0 && b < MERSI_GR_SAMPLE)
						{
							if (resampack[a].resam[b].num < MERSI_RESAM_MAXNUM)
							{
								resampack[a].resam[b].geo_ori[resampack[a].resam[b].num++] = ori[k].geo[i][j];
							}
						}
					}
				}
			}
		}
	}

	

}

//FPGA算法
void ResamFPGA(ResamplePacketGeoData *resampack, ResampleResultGeoData *resamresult)
{
	double dist_now = 0;
	double newdn = 0;
	double dist_sum = 0;
	int dist_num = 0;
	for (int i = 0; i < MERSI_GR_SAMPLE; i++)
	{
		for (int j = 0; j < MERSI_GR_RESAM_BUF; j++)
		{
			dist_num = resampack[j].resam[i].num;
			if (dist_num == 0)
			{
				resamresult[j].resam_grid[i].dn = 0;
			}
			else
			{
				dist_now = 0;
				newdn = 0;
				dist_sum = 0;
				for (int k = 0; k < dist_num; k++)
				{
					dist_now = (resampack[j].resam[i].geo_ori[k].x - resampack[j].resam[i].geo_grid.x)*(resampack[j].resam[i].geo_ori[k].x - resampack[j].resam[i].geo_grid.x)
						+ (resampack[j].resam[i].geo_ori[k].y - resampack[j].resam[i].geo_grid.y) * (resampack[j].resam[i].geo_ori[k].y - resampack[j].resam[i].geo_grid.y)
						+ (resampack[j].resam[i].geo_ori[k].z - resampack[j].resam[i].geo_grid.z) * (resampack[j].resam[i].geo_ori[k].z - resampack[j].resam[i].geo_grid.z);
					if (dist_now == 0)
					{
						newdn = 0;
						dist_sum = 1;
					}
					else {
						newdn += resampack[j].resam[i].geo_ori[k].dn / dist_now;
						dist_sum += 1.0 / dist_now;
					}
				}
				if (dist_sum == 0)
					resamresult[j].resam_grid[i].dn = 0;
				else
					resamresult[j].resam_grid[i].dn = newdn / dist_sum;
			}
		}
	}

}


//红外重采样
bool MERSIResample
(
ushort														chnum,
ushort                                                      &serial_num,
deque<PayloadResampleGeoData, MERSI_GEO_DEQUE_SIZE>			&D_MERSI_GeoData,
deque<GridResampleGeoData, MERSI_RESAM_DEQUE_SIZE>			&D_GR_GeoData,
deque<ResamplePacketGeoData, MERSI_RESAM_DEQUE_SIZE>		&D_Resam_FPGA,
deque<ResampleResultGeoData, MERSI_RESAM_DEQUE_SIZE>	    &D_Resam_Pack,
deque<ResampleResultGeoData, MERSI_RESAM_DEQUE_SIZE>        &D_Resam_QQPT,
deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>     &D_Resam_QS
)
{
	//新网格起点的前一时刻之前的数据都退队列，中分前视1周期
	while (D_MERSI_GeoData.size()>1 && !D_GR_GeoData.empty() && D_MERSI_GeoData[1].Timetag <= D_GR_GeoData.front().FirstPointTime)
	{
		D_MERSI_GeoData.pop_front();
	}

	if (D_GR_GeoData.size() > 117)
	{
		printf("ab");
	}

	if (D_MERSI_GeoData.size() > 23)
	{
		printf("cd");
	}
	
	//数据不够则退出
	if (D_GR_GeoData.size() < MERSI_GR_RESAM_BUF || D_MERSI_GeoData.size() < MERSI_RESAM_BUF)
		return false;

	PayloadResampleGeoData MERSI_GeoData[MERSI_RESAM_BUF];						//投影输入--定位定标数据
	GeoPoint GR_GeoData[MERSI_GR_RESAM_BUF][MERSI_GR_SAMPLE];					//投影输入--新网格数据
	ResamplePacketGeoData resampack[MERSI_GR_RESAM_BUF];						//投影输出--送往FPGA数据
	memset(&resampack, 0, sizeof(ResamplePacketGeoData)*MERSI_GR_RESAM_BUF);
	ResampleResultGeoData resamresult[MERSI_GR_RESAM_BUF];						//重采样输出--重采样数据
	memset(&resamresult, 0, sizeof(ResampleResultGeoData)*MERSI_GR_RESAM_BUF);

	//新网格数据读取同时退队列
	for (int i = 0; i < MERSI_GR_RESAM_BUF; i++)
	{
		//投影
		resampack[i].Product_Property = 0x001C;                 //L1产品属性
		resampack[i].Product_ID = Mersi_resamID[chnum];			//产品编号
		resampack[i].Payload_ID = 0x0001;						//载荷标识
		resampack[i].Payload_chID = Mersi_chID[chnum];          //通道编号
		resampack[i].Geo_Period = 0x0043;						//生成周期
		resampack[i].Pack_Length = 299626;						//长度299648-22=299626
		resampack[i].Pack_Seque = serial_num;					//包序列计数

		resampack[i].FirstPointTime = timeformatexchange(D_GR_GeoData.front().FirstPointTime);		//时间戳
		resampack[i].FPGeo = D_GR_GeoData.front().FPGeo;
		resampack[i].MeshScalingFactor = mix2(0,0);

		memcpy(GR_GeoData[i], D_GR_GeoData.front().geo, sizeof(GeoPoint)*MERSI_GR_SAMPLE);
		
		//新网格数据先搬运到指定位置
		for (int j = 0; j < MERSI_GR_SAMPLE; j++)
		{
			resampack[i].resam[j].num = 0;
			resampack[i].resam[j].geo_grid = GR_GeoData[i][j];
		}

		//重采样
		resamresult[i].Product_Property = 0x001C;               //L1产品属性
		resamresult[i].Product_ID = Mersi_resamID[chnum];		//产品编号
		resamresult[i].Payload_ID = 0x0001;						//载荷标识
		resamresult[i].Payload_chID = Mersi_chID[chnum];        //通道编号
		resamresult[i].Geo_Period = 0x0043;						//生成周期
		resamresult[i].Pack_Length = 12492;						//长度12514-22=12492
		resamresult[i].Pack_Seque = serial_num++;               //包序列计数

		resamresult[i].FirstPointTime = timeformatexchange(D_GR_GeoData.front().FirstPointTime);		//时间戳
		resamresult[i].FPGeo = D_GR_GeoData.front().FPGeo;
		resamresult[i].MeshScalingFactor = mix2(0, 0);
		//新网格数据先搬运到指定位置
		for (int j = 0; j < MERSI_GR_SAMPLE; j++)
		{
			resamresult[i].resam_grid[j].lat = GR_GeoData[i][j].lat;
			resamresult[i].resam_grid[j].lon = GR_GeoData[i][j].lon;
		}

		D_GR_GeoData.pop_front();
	}
	//计算网格辅助数据
	GridAuxData  auxdata = CalGridAuxData((GeoPoint*)GR_GeoData, MERSI_GR_RESAM_BUF, MERSI_GR_SAMPLE);

	for (int i = 0; i < MERSI_RESAM_BUF; i++)
	{
		memcpy(&MERSI_GeoData[i], &D_MERSI_GeoData[i], sizeof(PayloadResampleGeoData));
	}

	GeoDataAlign(MERSI_GeoData, auxdata, resampack);//投影算法
	ResamFPGA(resampack, resamresult);//重采样算法

	for (int i = 0; i < MERSI_GR_RESAM_BUF; i++)
	{
		resampack[i].Check_sum = sum2Bytes(&resampack[i], sizeof(resampack[i]));//校验和
		resampack[i].End_mark = 0X1B14f280;										//结束符
		//D_Resam_FPGA.push_back(ResamplePacketGeoData(resampack[i].Product_Property, resampack[i].Product_ID, resampack[i].Payload_ID, resampack[i].Payload_chID, resampack[i].Geo_Period, resampack[i].Pack_Length, resampack[i].Pack_Seque, resampack[i].FirstPointTime, resampack[i].FPGeo, resampack[i].MeshScalingFactor, resampack[i].resam, resampack[i].Check_sum, resampack[i].End_mark));
		D_Resam_FPGA.push_back(resampack[i]);

		resamresult[i].Check_sum = sum2Bytes(&resamresult[i], sizeof(resamresult[i]));//校验和
		resamresult[i].End_mark = 0X1B14f280;										  //结束符
		D_Resam_Pack.push_back(ResampleResultGeoData(resamresult[i].Product_Property, resamresult[i].Product_ID, resamresult[i].Payload_ID, resamresult[i].Payload_chID, resamresult[i].Geo_Period, resamresult[i].Pack_Length, resamresult[i].Pack_Seque, resamresult[i].FirstPointTime, resamresult[i].FPGeo, resamresult[i].MeshScalingFactor, resamresult[i].resam_grid, resamresult[i].Check_sum, resamresult[i].End_mark));

		if (chnum < 3)
		{
			D_Resam_QS.push_back(resamresult[i]);
			D_Resam_QQPT.push_back(resamresult[i]);
		}
		if (chnum == 7)
		{
			D_Resam_QS.push_back(resamresult[i]);
		}
	}

	return true;
}


