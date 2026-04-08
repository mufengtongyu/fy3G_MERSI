#include "MERSI_QS.h"


bool MERSIVISQSeeCal
(
	ushort                                                      &serial_visqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		*D_MERSI_ResamData,
	deque<VISQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>           &D_MERSI_VISQS_Pack
	)
{
	if (D_MERSI_ResamData[0].size() > 0 && D_MERSI_ResamData[1].size() > 0 && D_MERSI_ResamData[2].size() > 0)
	{
		double AT = timeformatedchange(D_MERSI_ResamData[0][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][0].FirstPointTime.Timetag_ms);
		double BT = timeformatedchange(D_MERSI_ResamData[1][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][0].FirstPointTime.Timetag_ms);
		double CT = timeformatedchange(D_MERSI_ResamData[2][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][0].FirstPointTime.Timetag_ms);
		
		double Timemax = AT;
		if (BT > Timemax)
		{
			Timemax = BT;
		}
		if (CT > Timemax)
		{
			Timemax = CT;
		}

		while (D_MERSI_ResamData[0].size() > 0 && timeformatedchange(D_MERSI_ResamData[0][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][0].FirstPointTime.Timetag_ms) < Timemax)
		{
			D_MERSI_ResamData[0].pop_front();
		}
		while (D_MERSI_ResamData[1].size() > 0 && timeformatedchange(D_MERSI_ResamData[1][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][0].FirstPointTime.Timetag_ms) < Timemax)
		{
			D_MERSI_ResamData[1].pop_front();
		}
		while (D_MERSI_ResamData[2].size() > 0 && timeformatedchange(D_MERSI_ResamData[2][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][0].FirstPointTime.Timetag_ms) < Timemax)
		{
			D_MERSI_ResamData[2].pop_front();
		}

		if (D_MERSI_ResamData[0].size() > 800 && D_MERSI_ResamData[1].size() > 800 && D_MERSI_ResamData[2].size() > 800)
		{
			AT = timeformatedchange(D_MERSI_ResamData[0][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][0].FirstPointTime.Timetag_ms);
			BT = timeformatedchange(D_MERSI_ResamData[1][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][0].FirstPointTime.Timetag_ms);
			CT = timeformatedchange(D_MERSI_ResamData[2][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][0].FirstPointTime.Timetag_ms);

			double AT_L = timeformatedchange(D_MERSI_ResamData[0][799].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][799].FirstPointTime.Timetag_ms);
			double BT_L = timeformatedchange(D_MERSI_ResamData[1][799].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][799].FirstPointTime.Timetag_ms);
			double CT_L = timeformatedchange(D_MERSI_ResamData[2][799].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][799].FirstPointTime.Timetag_ms);

			if (AT == BT && AT == CT && fabs(AT_L - BT_L) < 20 * 66.7 && fabs(AT_L - CT_L) < 20 * 66.7)
			{
				ResampleResultGeoData load[800][3];
				VISQSeePacketGeoData visqs;
				for (int i = 0; i < 3; i++)
				{
					for (int j = 0; j < 800; j++)
					{
						load[j][i] = D_MERSI_ResamData[i].front();
						D_MERSI_ResamData[i].pop_front();
					}
				}

				for (int i = 0; i < 800; i++)
				{
					for (int j = 0; j < 390; j++)
					{
						for (int k = 0; k < 3; k++)
						{
							visqs.VisQS[k][i][j] = load[i][k].resam_grid[j * 4].dn;
						}
						visqs.VisLonLat[0][i][j] = load[i][0].resam_grid[j * 4].lon;
						visqs.VisLonLat[1][i][j] = load[i][0].resam_grid[j * 4].lat;
					}
				}

				visqs.Product_Property = 0x0020;                //L2产品属性
				visqs.Product_ID = 49;							//产品编号
				visqs.Payload_ID = 0x0001;						//载荷标识
				visqs.Payload_chID = 0000;			            //通道编号
				visqs.Pack_Seque = serial_visqs++;

				visqs.FTimetag = load[0][0].FirstPointTime;
				visqs.LTimetag = load[799][0].FirstPointTime;
				visqs.Rowlength = 390;
				visqs.Collength = 800;
				visqs.JPEGrar = 0;

				visqs.End_mark = 0X1B14f280;
				D_MERSI_VISQS_Pack.push_back(visqs);

				return true;
			}
		}
	}
	return false;
}


bool MERSIVISQSeeCal2
(
	ushort                                                      &serial_visqs,
	ushort                                                      &visqs_times,
	VISQSeePacketGeoData                                        &visqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		*D_MERSI_ResamData,
	deque<VISQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>           &D_MERSI_VISQS_Pack
	)
{
	if (D_MERSI_ResamData[0].size() > 0 && D_MERSI_ResamData[1].size() > 0 && D_MERSI_ResamData[2].size() > 0)
	{
		double AT = timeformatedchange(D_MERSI_ResamData[0][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][0].FirstPointTime.Timetag_ms);
		double BT = timeformatedchange(D_MERSI_ResamData[1][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][0].FirstPointTime.Timetag_ms);
		double CT = timeformatedchange(D_MERSI_ResamData[2][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][0].FirstPointTime.Timetag_ms);

		double Timemax = AT;
		if (BT > Timemax)
		{
			Timemax = BT;
		}
		if (CT > Timemax)
		{
			Timemax = CT;
		}

		while (D_MERSI_ResamData[0].size() > 0 && timeformatedchange(D_MERSI_ResamData[0][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][0].FirstPointTime.Timetag_ms) < Timemax)
		{
			D_MERSI_ResamData[0].pop_front();
		}
		while (D_MERSI_ResamData[1].size() > 0 && timeformatedchange(D_MERSI_ResamData[1][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][0].FirstPointTime.Timetag_ms) < Timemax)
		{
			D_MERSI_ResamData[1].pop_front();
		}
		while (D_MERSI_ResamData[2].size() > 0 && timeformatedchange(D_MERSI_ResamData[2][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][0].FirstPointTime.Timetag_ms) < Timemax)
		{
			D_MERSI_ResamData[2].pop_front();
		}

		if (D_MERSI_ResamData[0].size() > 200 && D_MERSI_ResamData[1].size() > 200 && D_MERSI_ResamData[2].size() > 200)
		{
			AT = timeformatedchange(D_MERSI_ResamData[0][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][0].FirstPointTime.Timetag_ms);
			BT = timeformatedchange(D_MERSI_ResamData[1][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][0].FirstPointTime.Timetag_ms);
			CT = timeformatedchange(D_MERSI_ResamData[2][0].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][0].FirstPointTime.Timetag_ms);

			double AT_L = timeformatedchange(D_MERSI_ResamData[0][199].FirstPointTime.Timetag_day, D_MERSI_ResamData[0][199].FirstPointTime.Timetag_ms);
			double BT_L = timeformatedchange(D_MERSI_ResamData[1][199].FirstPointTime.Timetag_day, D_MERSI_ResamData[1][199].FirstPointTime.Timetag_ms);
			double CT_L = timeformatedchange(D_MERSI_ResamData[2][199].FirstPointTime.Timetag_day, D_MERSI_ResamData[2][199].FirstPointTime.Timetag_ms);

			if (AT == BT && AT == CT && fabs(AT_L - BT_L) < 5 * 66.7 && fabs(AT_L - CT_L) < 5 * 66.7)
			{
				ResampleResultGeoData load[200][3];

				for (int i = 0; i < 3; i++)
				{
					for (int j = 0; j < 200; j++)
					{
						load[j][i] = D_MERSI_ResamData[i].front();
						D_MERSI_ResamData[i].pop_front();
					}
				}

				for (int i = 0; i < 200; i++)
				{
					for (int j = 0; j < 390; j++)
					{
						for (int k = 0; k < 3; k++)
						{
							visqs.VisQS[k][i+ 200 * visqs_times][j] = load[i][k].resam_grid[j * 4].dn;
						}

						visqs.VisLonLat[0][i+ 200 * visqs_times][j] = load[i][0].resam_grid[j * 4].lon;
						visqs.VisLonLat[1][i+ 200 * visqs_times][j] = load[i][0].resam_grid[j * 4].lat;
					}
				}

				if (visqs_times == 3)
				{
					visqs.Product_Property = 0x0020;                //L2产品属性
					visqs.Product_ID = 49;							//产品编号
					visqs.Payload_ID = 0x0001;						//载荷标识
					visqs.Payload_chID = 0000;			            //通道编号
					visqs.Pack_Seque = serial_visqs++;

					visqs.FTimetag = load[0][0].FirstPointTime;
					visqs.LTimetag = load[199][0].FirstPointTime;
					visqs.Rowlength = 390;
					visqs.Collength = 800;
					visqs.JPEGrar = 0;

					visqs.End_mark = 0X1B14f280;
					D_MERSI_VISQS_Pack.push_back(visqs);
					visqs_times = 0;
				}
				else 
				{
					visqs_times++;
				}
				return true;
			}
			else
			{
				D_MERSI_ResamData[0].pop_front();
			}
		}
	}
	return false;
}


bool MERSIIRQSeeCal
(
	ushort                                                      &serial_irqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		&D_MERSI_ResamData,
	deque<IRQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>            &D_MERSI_IRQS_Pack
	)
{
	if (D_MERSI_ResamData.size() > 800)
	{
		ResampleResultGeoData load[800];
		IRQSeePacketGeoData irqs;
		
		for (int i = 0; i < 800; i++)
		{
			load[i] = D_MERSI_ResamData.front();
			D_MERSI_ResamData.pop_front();
		}
		
		for (int i = 0; i < 800; i++)
		{
			for (int j = 0; j < 390; j++)
			{
				irqs.IrQS[i][j] = load[i].resam_grid[j * 4].dn;
				irqs.IrLonLat[0][i][j] = load[i].resam_grid[j * 4].lon;
				irqs.IrLonLat[1][i][j] = load[i].resam_grid[j * 4].lat;
			}
		}

		irqs.Product_Property = 0x0020;                //L2产品属性
		irqs.Product_ID = 50;							//产品编号
		irqs.Payload_ID = 0x0001;						//载荷标识
		irqs.Payload_chID = 0000;			            //通道编号
		irqs.Pack_Seque = serial_irqs++;

		irqs.FTimetag = load[0].FirstPointTime;
		irqs.LTimetag = load[799].FirstPointTime;
		irqs.Rowlength = 390;
		irqs.Collength = 800;
		irqs.JPEGrar = 0;

		irqs.End_mark = 0X1B14f280;
		D_MERSI_IRQS_Pack.push_back(irqs);

		return true;
	}
	return false;
}


bool MERSIIRQSeeCal2
(
	ushort                                                      &serial_irqs,
	ushort                                                      &irqs_times,
	IRQSeePacketGeoData                                         &irqs,
	deque<ResampleResultGeoData, MERSI_RESAM_QS_DEQUE_SIZE>		&D_MERSI_ResamData,
	deque<IRQSeePacketGeoData, MERSI_GEO_DEQUE_SIZE>            &D_MERSI_IRQS_Pack
	)
{
	if (D_MERSI_ResamData.size() > 200)
	{
		ResampleResultGeoData load[200];

		for (int i = 0; i < 200; i++)
		{
			load[i] = D_MERSI_ResamData.front();
			D_MERSI_ResamData.pop_front();
		}

		for (int i = 0; i < 200; i++)
		{
			for (int j = 0; j < 390; j++)
			{
				irqs.IrQS[i + 200 * irqs_times][j] = load[i].resam_grid[j * 4].dn;
				irqs.IrLonLat[0][i + 200 * irqs_times][j] = load[i].resam_grid[j * 4].lon;
				irqs.IrLonLat[1][i + 200 * irqs_times][j] = load[i].resam_grid[j * 4].lat;
			}
		}

		if (irqs_times == 3)
		{
			irqs.Product_Property = 0x0020;                //L2产品属性
			irqs.Product_ID = 50;							//产品编号
			irqs.Payload_ID = 0x0001;						//载荷标识
			irqs.Payload_chID = 0000;			            //通道编号
			irqs.Pack_Seque = serial_irqs++;

			irqs.FTimetag = load[0].FirstPointTime;
			irqs.LTimetag = load[199].FirstPointTime;
			irqs.Rowlength = 390;
			irqs.Collength = 800;
			irqs.JPEGrar = 0;

			irqs.End_mark = 0X1B14f280;
			D_MERSI_IRQS_Pack.push_back(irqs);
			irqs_times = 0;
		}
		else
		{
			irqs_times++;
		}
		return true;
	}
	return false;
}