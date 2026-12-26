/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _BTMTK_SCO_H
#define _BTMTK_SCO_H

#include <linux/types.h>

struct btmtk_sco;
struct hci_dev;
struct platform_device;
struct sk_buff;

struct btmtk_sco *btmtk_sco_init(struct platform_device *pdev);
int btmtk_sco_start(struct btmtk_sco *sco, struct hci_dev *hdev,
		    bool transparent);
bool btmtk_sco_stop(struct btmtk_sco *sco, struct hci_dev *hdev);
int btmtk_sco_send(struct btmtk_sco *sco, struct sk_buff *skb);

#endif
