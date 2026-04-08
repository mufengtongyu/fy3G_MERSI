#pragma once
#include "GeoFunction.h"

bool MERSIQqptPack1
(
	ushort                                                      chnum,
	ushort                                                      &serial_qqpt,
	GeoLonLatPoint                                              qqpt_add[],
	deque<ResampleResultGeoData, MERSI_RESAM_DEQUE_SIZE>		&D_MERSI_GeoData,
	deque<QQPTPacketGeoData1, MERSI_RESAM_DEQUE_SIZE>			&D_MERSI_PackData
	);

bool MERSIQqptCal2
(
	deque<QQPTPacketGeoData1, MERSI_RESAM_DEQUE_SIZE>			*D_MERSI_PackData1,
	float                                                       qqpt[][MERSI_QQPT_COL][MERSI_QQPT_ROW],
	ushort                                                      ptmode
	);

bool MERSIQqptPack2
(
	ushort                                                      &serial_qqpt,
	ushort                                                      ptmode,
	float                                                       qqpt[][MERSI_QQPT_COL][MERSI_QQPT_ROW],
	deque<QQPTPacketGeoData2, MERSI_GEO_DEQUE_SIZE>				&D_MERSI_PackData2
	);