#pragma once
#include "GeoFunction.h"


bool MERSIVISQSeeCal
(
	ushort                                                      &serial_visqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		*D_MERSI_ResamData,
	deque<VISQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>           &D_MERSI_VISQS_Pack
	);

bool MERSIVISQSeeCal2
(
	ushort                                                      &serial_visqs,
	ushort                                                      &visqs_times,
	VISQSeePacketGeoData                                        &visqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		*D_MERSI_ResamData,
	deque<VISQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>           &D_MERSI_VISQS_Pack
	);

bool MERSIIRQSeeCal
(
	ushort                                                      &serial_irqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		&D_MERSI_ResamData,
	deque<IRQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>            &D_MERSI_IRQS_Pack
	);

bool MERSIIRQSeeCal2
(
	ushort                                                      &serial_irqs,
	ushort                                                      &irqs_times,
	IRQSeePacketGeoData                                         &irqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		&D_MERSI_ResamData,
	deque<IRQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>            &D_MERSI_IRQS_Pack
	);