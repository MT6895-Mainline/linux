// SPDX-License-Identifier: GPL-2.0
/* MT6895 firmware reserves a fixed receive slot even without an ultrasonic client. */
#include <linux/soc/mediatek/mtk_tinysys_ipi.h>

#include "scp.h"
#include "elliptic-ipi.h"
#include "rubens-elliptic.h"

#define IPI_IN_ELLIPTIC_ULTRA_0	40

static u32 elliptic_payload[16];
static bool registered;

static int elliptic_ipi_receive(unsigned int id, void *priv, void *data,
				unsigned int len)
{
	rubens_elliptic_receive(data, len);
	return 0;
}

void elliptic_ipi_register(void)
{
	int ret;

	ret = mtk_ipi_register(&scp_ipidev, IPI_IN_ELLIPTIC_ULTRA_0,
			       elliptic_ipi_receive, NULL, elliptic_payload);
	if (!ret)
		WRITE_ONCE(registered, true);
	else if (ret != IPI_DUPLEX)
		pr_warn("sensorhub: Elliptic IPI registration failed: %d\n", ret);
}

void elliptic_ipi_unregister(void)
{
	if (!READ_ONCE(registered))
		return;

	WRITE_ONCE(registered, false);
	mtk_ipi_unregister(&scp_ipidev, IPI_IN_ELLIPTIC_ULTRA_0);
}

bool elliptic_ipi_ready(void)
{
	return READ_ONCE(registered);
}
