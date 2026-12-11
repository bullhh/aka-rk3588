/* SPDX-License-Identifier: Apache-2.0 */

#include "ivc_transport.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include <errno.h>
#include <stdint.h>

#define STARRY_PEER_ID 0U

int robot_ivc_open(struct robot_ivc *ivc)
{
	int status;

	if (ivc == NULL) {
		return -EINVAL;
	}
	status = ivshmem_open_peer(STARRY_PEER_ID, &ivc->channel);
	if (status == 0) {
		printk("ZEPHYR_IVSHMEM_READY peer=%u\n", STARRY_PEER_ID);
	}
	return status;
}

int robot_ivc_try_receive(struct robot_ivc *ivc, void *payload, size_t capacity,
				  size_t *length)
{
	int status;

	if (ivc == NULL || ivc->channel == NULL || payload == NULL ||
	    length == NULL) {
		return -EINVAL;
	}

	status = ivshmem_recv(ivc->channel, payload, capacity, 0);
	if (status < 0) {
		return status;
	}
	*length = (size_t)status;
	return 0;
}

int robot_ivc_send(struct robot_ivc *ivc, const void *payload, size_t length,
		   int timeout_ms)
{
	if (ivc == NULL || ivc->channel == NULL || payload == NULL) {
		return -EINVAL;
	}
	return ivshmem_send(ivc->channel, payload, length, timeout_ms);
}

int robot_ivc_close(struct robot_ivc *ivc)
{
	int status;

	if (ivc == NULL || ivc->channel == NULL) {
		return 0;
	}
	status = ivshmem_close(ivc->channel);
	ivc->channel = NULL;
	return status;
}
