#pragma once

#include "GeoFunction.h"
#include "MERSI_GeoLocation.h"
#include "GR_GeoLocation.h"

//中分定位定标
bool MERSIGeoCalib(
	ushort													chnum,
	MERSI_GeoLocation										&MERSI_Geo,
	ushort                                                  &serial_num,
	deque<PayloadData, MERSI_ORG_DEQUE_SIZE>				&D_CamData,
	deque<AttitudeData, MERSI_ORG_DEQUE_SIZE>				&D_AttData,
	deque<GPSData, MERSI_ORG_DEQUE_SIZE>					&D_GPSData,
	deque<LocationPacketGeoData, MERSI_GEO_DEQUE_SIZE>		&D_MERSI_Geo_Pack,
	deque<PayloadResampleGeoData, MERSI_GEO_DEQUE_SIZE>		&D_MERSI_Geo_Resam
	)
{
	LocationPacketGeoData Pack_GeoData;		//定位定标下传数据
	PayloadResampleGeoData Resam_GeoData;	//定位定标重采样数据
	MERSIData buf_Data;

	//载荷数据队列剔除

	while (!D_CamData.empty() && !D_AttData.empty() && !D_GPSData.empty() && (D_CamData.front().FirstPointTimetag < D_AttData.front().Timetag ||
		D_CamData.front().FirstPointTimetag < D_GPSData.front().Timetag))
	{
		D_CamData.pop_front();
	}

	//姿态队列数据剔除
	while (D_CamData.size() > 0 && D_AttData.size() > 1 && D_AttData[1].Timetag < D_CamData.front().FirstPointTimetag)
	{
		D_AttData.pop_front();
	}

	//GPS队列数据剔除
	while (D_CamData.size() > 0 && D_GPSData.size() > 1 && D_GPSData[1].Timetag < D_CamData.front().FirstPointTimetag)
	{
		D_GPSData.pop_front();
	}

	if (D_CamData.size() < 1 || D_AttData.size() < MERSI_GEO_BUF || D_GPSData.size() < MERSI_GEO_BUF)
		return false;

	//载荷数据搬运

	buf_Data.camdata = D_CamData.front();
	D_CamData.pop_front();

	//辅助数据搬运
	for (int c = 0; c < MERSI_GEO_BUF; c++)
	{
		buf_Data.attdata[c] = D_AttData[c];
		buf_Data.gpsdata[c] = D_GPSData[c];
	}

	if (!MERSI_Geo.CalCoordinate(buf_Data, Resam_GeoData, Pack_GeoData))
	{
		printf("mersi error\n");
		return false;
	}

	//定位定标数据入下传队列+辅助数据打包
	Pack_GeoData.Product_Property = 0x0010;                 //L1产品属性
	Pack_GeoData.Product_ID = Mersi_geoID[chnum];			//产品编号
	Pack_GeoData.Payload_ID = 0x0001;						//载荷标识
	Pack_GeoData.Payload_chID = Mersi_chID[chnum];          //通道编号
	Pack_GeoData.Geo_Period = 0x029B;						//生成周期
	Pack_GeoData.Pack_Length = 124816;						//长度124838-22=124816
	Pack_GeoData.Pack_Seque = serial_num++;					//包序列计数
	
	Pack_GeoData.Check_sum = sum2Bytes(&Pack_GeoData, sizeof(Pack_GeoData)); //校验和
	Pack_GeoData.End_mark = 0X1B14f280;                     //结束符
	D_MERSI_Geo_Pack.push_back(LocationPacketGeoData(Pack_GeoData.Product_Property, Pack_GeoData.Product_ID, Pack_GeoData.Payload_ID, Pack_GeoData.Payload_chID, Pack_GeoData.Geo_Period, Pack_GeoData.Pack_Length, Pack_GeoData.Pack_Seque, Pack_GeoData.Timetag, Pack_GeoData.FirstPointTime, Pack_GeoData.FPGeo, Pack_GeoData.geo, Pack_GeoData.Check_sum, Pack_GeoData.End_mark));

	//定位定标数据入重采样过程队列
	Resam_GeoData.Timetag = buf_Data.camdata.FirstPointTimetag;
	D_MERSI_Geo_Resam.push_back(Resam_GeoData);

	return true;
}


//新网格定位
bool GRGeoCalib
(
GR_GeoLocation														&GR_Geo,
ushort                                                              &serial_num,
double																&TimeTag,
deque<GPSData, MERSI_ORG_DEQUE_SIZE>								&D_GPSData,
deque<GRPacketGeoData, MERSI_RESAM_DEQUE_SIZE>						&D_GR_Geo_Pack,
deque<GridResampleGeoData, MERSI_RESAM_DEQUE_SIZE>					*D_GR_GeoData
)
{
	GRPacketGeoData Pack_GeoData;
	GridResampleGeoData Resam_GeoData;	//新网格重采样数据
	GRData buf_Data;

	//GPS队列数据剔除
	if (TimeTag < 1.0)
		return false;

	while (D_GPSData.size() > 1 && D_GPSData[1].Timetag < TimeTag)
	{
		D_GPSData.pop_front();
	}

	if (D_GPSData.size() < MERSI_GR_GEO_BUF)
		return false;

	//时间戳数据搬运
	buf_Data.Timetag = TimeTag;

	//辅助数据搬运
	for (int i = 0; i < MERSI_GR_GEO_BUF; i++)
	{
		buf_Data.gpsdata[i] = D_GPSData[i];
	}


	if (!GR_Geo.CalCoordinate(buf_Data, Pack_GeoData, Resam_GeoData))
	{
		printf("新网格生成失败!\n");
		return false;
	}

	TimeTag += MERSI_GR_TIMEGAP;

	//新网格数据入下传队列+辅助数据打包
	Pack_GeoData.Product_Property = 0x001C;                 //L1产品属性
	Pack_GeoData.Product_ID = 41;							//产品编号
	Pack_GeoData.Payload_ID = 0x0000;						//载荷标识
	Pack_GeoData.Payload_chID = 0x0001;				        //通道编号
	Pack_GeoData.Geo_Period = 0x0043;						//生成周期
	Pack_GeoData.Pack_Length = 0x0000186A;					//长度6250
	Pack_GeoData.Pack_Seque = serial_num++;					//包序列计数

	Pack_GeoData.Check_sum = sum2Bytes(&Pack_GeoData, sizeof(Pack_GeoData)); //校验和
	Pack_GeoData.End_mark = 0X1B14f280;                     //结束符
	D_GR_Geo_Pack.push_back(GRPacketGeoData(Pack_GeoData.Product_Property, Pack_GeoData.Product_ID, Pack_GeoData.Payload_ID, Pack_GeoData.Payload_chID, Pack_GeoData.Geo_Period, Pack_GeoData.Pack_Length, Pack_GeoData.Pack_Seque, Pack_GeoData.FirstPointTime, Pack_GeoData.FPGeo, Pack_GeoData.geo, Pack_GeoData.Check_sum, Pack_GeoData.End_mark));

	//新网格数据入重采样过程队列
	for (int k = 0; k < MERSI_CH_DEAL; k++)
	{
		D_GR_GeoData[k].push_back(Resam_GeoData);
	}

	return true;
}




