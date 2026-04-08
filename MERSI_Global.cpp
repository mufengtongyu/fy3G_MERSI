#include "MERSI_Global.h"

//中分全球拼图算法

void calqqpt(ResampleResultGeoData MERSI_ResamData, GeoLonLatPoint qqpt_add[], short &lat_first)
{
	for (int i = 0; i < MERSI_GR_SAMPLE; i++)
	{
		//经度范围：-3.14 到 +3.14 纬度范围：-1.507 到 +1.507 经度2400pix，纬度1200pix
		if (MERSI_ResamData.resam_grid[i].dn != 0)//判断重采样点数据是否有效
		{
			qqpt_add[i].lon = (short)round(((double)MERSI_ResamData.resam_grid[i].lon + PI10000) / MERSI_QQPT_GAP);
			qqpt_add[i].lat = (short)round(((double)MERSI_ResamData.resam_grid[i].lat + PI5000) / MERSI_QQPT_GAP);
			qqpt_add[i].dn = MERSI_ResamData.resam_grid[i].dn;
		}
		else 
		{
			qqpt_add[i].lon = 0;
			qqpt_add[i].lat = 0;
			qqpt_add[i].dn = 0;
		}
	}
	lat_first = MERSI_ResamData.resam_grid[0].lat;//存储第一个纬度值
}

void MERSIQqptCal
(
	short                                                       &lat_first,
	GeoLonLatPoint                                              qqpt_add[],
	deque<ResampleResultGeoData, MERSI_RESAM_DEQUE_SIZE>		&D_MERSI_ResamData
	)
{
	ResampleResultGeoData MERSI_ResamData = D_MERSI_ResamData.front();
	calqqpt(MERSI_ResamData, qqpt_add, lat_first);
	D_MERSI_ResamData.pop_front();
}


bool MERSIQqptPack1
(
	ushort                                                      chnum,
	ushort                                                      &serial_qqpt,
	GeoLonLatPoint                                              qqpt_add[],
	deque<ResampleResultGeoData, MERSI_RESAM_DEQUE_SIZE>		&D_MERSI_ResamData,
	deque<QQPTPacketGeoData1, MERSI_RESAM_DEQUE_SIZE>			&D_MERSI_PackData
	)
{
	if (D_MERSI_ResamData.size() <= 1)
	{
		return false;
	}

	short lat = 0;
	MERSIQqptCal(lat, qqpt_add, D_MERSI_ResamData);

	QQPTPacketGeoData1 MERSI_PackData;

	MERSI_PackData.Product_Property = 0x0020;                //L2产品属性
	MERSI_PackData.Product_ID = 59;							//产品编号
	MERSI_PackData.Payload_ID = 0x0001;						//载荷标识
	MERSI_PackData.Payload_chID = Mersi_chID[chnum];			            //通道编号
	MERSI_PackData.Pack_Seque = serial_qqpt++;

	MERSI_PackData.Lat_data = lat;
	MERSI_PackData.Timetag = TimeFormat();
	MERSI_PackData.Zitu_ID = chnum;
	MERSI_PackData.Update_num = (ushort)1560;
	memcpy(MERSI_PackData.qqpt_add, qqpt_add, sizeof(GeoLonLatPoint)*MERSI_GR_SAMPLE);

	MERSI_PackData.End_mark = 0X1B14f280;

	D_MERSI_PackData.push_back(QQPTPacketGeoData1(MERSI_PackData.Product_Property, MERSI_PackData.Product_ID, MERSI_PackData.Payload_ID, MERSI_PackData.Payload_chID, MERSI_PackData.Pack_Seque, MERSI_PackData.Lat_data, MERSI_PackData.Timetag, MERSI_PackData.Zitu_ID, MERSI_PackData.Update_num, MERSI_PackData.qqpt_add, MERSI_PackData.End_mark));
	//D_MERSI_PackData.push_back(MERSI_PackData);
	return true;
}


//微波成像仪全球拼图算法
bool MERSIQqptCal2
(
	deque<QQPTPacketGeoData1, MERSI_RESAM_DEQUE_SIZE>			*D_MERSI_PackData1,
	float                                                       qqpt[][MERSI_QQPT_COL][MERSI_QQPT_ROW],
	ushort                                                      ptmode
	)
{
	for (int k = 0; k < MERSI_CH_QQPT; k++)
	{
		if (D_MERSI_PackData1[k].size() < 2)
		{
			return false;
		}

		QQPTPacketGeoData1 MERSI_PackData1 = D_MERSI_PackData1[k].front();
		D_MERSI_PackData1[k].pop_front();
		QQPTPacketGeoData1 MERSI_PackData2 = D_MERSI_PackData1[k].front();

		if (ptmode == 1)//升轨模式
		{
			if (SwapUShort(MERSI_PackData1.Lat_data) <SwapUShort(MERSI_PackData2.Lat_data))
			{
				for (int i = 0; i < SwapUShort(MERSI_PackData1.Update_num); i++)
				{
					qqpt[SwapUShort(MERSI_PackData1.Zitu_ID)][SwapUShort(MERSI_PackData1.qqpt_add[i].lat)][SwapUShort(MERSI_PackData1.qqpt_add[i].lon)] = SwapFloat(MERSI_PackData1.qqpt_add[i].dn);
				}
			}
		}
		else if (ptmode == 2)//降轨模式
		{
			if (SwapUShort(MERSI_PackData1.Lat_data) > SwapUShort(MERSI_PackData2.Lat_data))
			{
				for (int i = 0; i < SwapUShort(MERSI_PackData1.Update_num); i++)
				{
					qqpt[SwapUShort(MERSI_PackData1.Zitu_ID)][SwapUShort(MERSI_PackData1.qqpt_add[i].lat)][SwapUShort(MERSI_PackData1.qqpt_add[i].lon)] = SwapFloat(MERSI_PackData1.qqpt_add[i].dn);
				}
			}
		}
		else//混合模式
		{
			for (int i = 0; i < SwapUShort(MERSI_PackData1.Update_num); i++)
			{
				qqpt[SwapUShort(MERSI_PackData1.Zitu_ID)][SwapUShort(MERSI_PackData1.qqpt_add[i].lat)][SwapUShort(MERSI_PackData1.qqpt_add[i].lon)] = SwapFloat(MERSI_PackData1.qqpt_add[i].dn);
			}
		}
	}
	return true;
}

bool MERSIQqptPack2
(
	ushort                                                      &serial_qqpt,
	ushort                                                      ptmode,
	float                                                       qqpt[][MERSI_QQPT_COL][MERSI_QQPT_ROW],
	deque<QQPTPacketGeoData2, MERSI_GEO_DEQUE_SIZE>				&D_MERSI_PackData2
	)
{
	QQPTPacketGeoData2 MERSI_PackData2;

	MERSI_PackData2.Product_Property = 0x0020;                //L2产品属性
	MERSI_PackData2.Product_ID = 59;							//产品编号
	MERSI_PackData2.Payload_ID = 0x0001;						//载荷标识
	MERSI_PackData2.Payload_chID = 0000;			            //通道编号
	MERSI_PackData2.Geo_Period = 0xEA60;						//生成周期
	MERSI_PackData2.Pack_Length = 0x020F5808;				//长度
	MERSI_PackData2.Pack_Seque = serial_qqpt++;

	MERSI_PackData2.PTMode = ptmode;
	MERSI_PackData2.Timetag = TimeFormat();
	memcpy(MERSI_PackData2.qqpt, qqpt, sizeof(float) *MERSI_CH_QQPT *MERSI_QQPT_ROW*MERSI_QQPT_COL);

	MERSI_PackData2.Check_sum = sum2Bytes(&MERSI_PackData2, sizeof(QQPTPacketGeoData2)); //校验和
	MERSI_PackData2.End_mark = 0X1B14f280;

	D_MERSI_PackData2.push_back(QQPTPacketGeoData2(MERSI_PackData2.Product_Property, MERSI_PackData2.Product_ID, MERSI_PackData2.Payload_ID, MERSI_PackData2.Payload_chID, MERSI_PackData2.Geo_Period, MERSI_PackData2.Pack_Length, MERSI_PackData2.Pack_Seque, MERSI_PackData2.PTMode, MERSI_PackData2.Timetag, MERSI_PackData2.qqpt, MERSI_PackData2.Check_sum, MERSI_PackData2.End_mark));

	return true;
}



