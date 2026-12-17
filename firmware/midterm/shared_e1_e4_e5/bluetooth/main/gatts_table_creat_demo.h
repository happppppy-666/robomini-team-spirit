/*
 * SPDX-FileCopyrightText: 2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */


#include <stdio.h>
#include <stdlib.h>
#include <string.h>


/* Attributes State Machine */
enum
{
    IDX_SVC,

    IDX_CHAR_TX_DECL,
    IDX_CHAR_TX_VAL,
    IDX_CHAR_TX_CFG,

    IDX_CHAR_RX_DECL,
    IDX_CHAR_RX_VAL,

    HRS_IDX_NB,
};
