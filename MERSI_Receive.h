#pragma once

#include "GeoFunction.h"
//参数上注
void MERSIParaLoad(MERSIUpload &MERSI_ParaUpLoad);

//中分收数
bool MERSIReadOnePack(
	char												*srcpack,
	deque<PayloadData, MERSI_ORG_DEQUE_SIZE>			*D_CamData,
	deque<AttitudeData, MERSI_ORG_DEQUE_SIZE>			*D_AttData,
	deque<GPSData, MERSI_ORG_DEQUE_SIZE>				*D_GPSData
	);

//1553B解包
bool B1553ReadOnePack(
	char											*srcpack,
	deque<GPSData, MERSI_ORG_DEQUE_SIZE>			    &D_GRGPSData
	);

