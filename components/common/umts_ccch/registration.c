// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/ccch.h"
#include <errno.h>
#include <string.h>

/* TS 25.331 UL-CCCH-Message, unaligned PER, root fields only. */
static void put(uint8_t *p, unsigned *pos, unsigned value, unsigned width)
{
    while (width) {
        unsigned i = (*pos)++;
        p[i / 8] |= ((value >> --width) & 1u) << (7 - i % 8);
    }
}

int umts_ccch_registration(const char *digits, size_t length, uint8_t *tb, size_t room)
{
    if (!digits || !tb || length < 6 || length > 21) return -EINVAL;
    if (room < UMTS_CCCH_TB_BYTES) return -ENOSPC;
    uint8_t block[UMTS_CCCH_TB_BYTES] = {0};
    unsigned pos = 0;
    put(block, &pos, 0, 2); /* TS 25.321 TCTF for CCCH on FDD RACH */
    put(block, &pos, 0, 1); /* no integrityCheckInfo for initial request */
    put(block, &pos, 1, 2); /* rrcConnectionRequest */
    put(block, &pos, 0, 2); /* no measurements or extensions */
    put(block, &pos, 0, 3); /* initialUE-Identity.imsi */
    put(block, &pos, length - 6, 4);
    for (size_t i = 0; i < length; i++) {
        if (digits[i] < '0' || digits[i] > '9') return -EINVAL;
        put(block, &pos, digits[i] - '0', 4);
    }
    put(block, &pos, 12, 5); /* establishmentCause.registration */
    put(block, &pos, 0, 1);  /* protocolErrorIndicator.noError */
    memcpy(tb, block, sizeof block);
    return (int)pos;
}

/* OpenBTS lab SRB1 on RACH. The only transaction this probe supports
 * uses fresh, synthetic UE state and does not continue into NAS. */
int umts_setup_complete(uint16_t crnti,unsigned transaction,uint8_t *tb,size_t room)
{
    if (!tb || transaction>3 || !crnti) return -EINVAL;
    if (room<UMTS_CCCH_TB_BYTES) return -ENOSPC;
    memset(tb,0,UMTS_CCCH_TB_BYTES);
    unsigned pos=0;
    put(tb,&pos,1,2);            /* FDD RACH, DCCH */
    put(tb,&pos,1,2);            /* C-RNTI */
    put(tb,&pos,crnti,16);
    put(tb,&pos,0,4);            /* C/T = SRB1 minus one */
    put(tb,&pos,1,8);            /* UM sequence 0, extension follows */
    put(tb,&pos,0xf9,8);         /* explicit start of the first UM SDU */
    put(tb,&pos,7*2+1,8);        /* seven bytes, another LI */
    put(tb,&pos,0xfe,8);         /* remainder is padding */
    put(tb,&pos,0,1);            /* initial UL DCCH */
    put(tb,&pos,18,5);           /* rrcConnectionSetupComplete */
    put(tb,&pos,0,3);            /* optional capabilities absent */
    put(tb,&pos,transaction,2);
    put(tb,&pos,1,2);            /* two START entries */
    for (unsigned domain=0;domain<2;domain++) {
        put(tb,&pos,domain,1);
        put(tb,&pos,0,20);
    }
    return (int)pos;
}

/* TS 24.008 9.4.1, packet-only lab profile, no previous packet context.
 * Derive the identity from the same synthetic sequence as the RRC probe.
 * No subscriber data, registration timers or authentication processing. */
static void lab_attach(uint8_t nas[29])
{
    unsigned n=0;
    nas[n++]=0x08; nas[n++]=1;          /* GMM Attach Request */
    nas[n++]=2; nas[n++]=1; nas[n++]=0; /* MS network capability */
    nas[n++]=0x71;                      /* no prior GPRS key, packet attach */
    nas[n++]=0; nas[n++]=0;             /* DRX */
    nas[n++]=8; nas[n++]=9;             /* digit zero, odd, IMSI */
    for (unsigned j=1;j<15;j+=2) nas[n++]=j%10+16*((j+1)%10);
    /* Local test RAI 001-01, LAC 132, RAC 100. */
    nas[n++]=0; nas[n++]=0xf1; nas[n++]=0x10;
    nas[n++]=0; nas[n++]=132; nas[n++]=100;
    nas[n++]=5;
    unsigned pos=n*8;
    put(nas,&pos,0,4);  /* no GSM access */
    put(nas,&pos,28,7); /* capability bit length */
    put(nas,&pos,0,11);
    put(nas,&pos,3,2);  /* revision and UTRA FDD */
    put(nas,&pos,0,16); /* remaining flags and end of list */
}

int umts_lab_packet_request(uint16_t crnti,unsigned segment,uint8_t *tb,size_t room)
{
    if (!crnti || segment>1 || !tb) return -EINVAL;
    if (room<UMTS_CCCH_TB_BYTES) return -ENOSPC;
    uint8_t nas[29]={0}, msg[34]={0};
    lab_attach(nas);
    unsigned pos=0;
    put(msg,&pos,0,1);
    put(msg,&pos,5,5);  /* UL-DCCH initialDirectTransfer */
    put(msg,&pos,0,2);  /* no measurements or extensions */
    put(msg,&pos,1,1);  /* PS domain */
    put(msg,&pos,0,2);  /* Release 99, GSM-MAP */
    put(msg,&pos,4,3);  /* UE-initiated event */
    put(msg,&pos,123,10); /* (synthetic identity div 10) mod 1000 */
    put(msg,&pos,0,1); /* GSM-MAP IDNNS dummy */
    put(msg,&pos,sizeof nas-1,12);
    for (unsigned j=0;j<sizeof nas;j++) put(msg,&pos,nas[j],8);

    memset(tb,0,UMTS_CCCH_TB_BYTES);
    pos=0;
    put(tb,&pos,5,4);         /* RACH DCCH, C-RNTI */
    put(tb,&pos,crnti,16);
    put(tb,&pos,2,4);         /* SRB3 */
    put(tb,&pos,1,1);         /* AM data */
    put(tb,&pos,segment,12);
    put(tb,&pos,segment,1);   /* poll on last block */
    put(tb,&pos,segment,2);   /* length indicator only on last */
    if (!segment) memcpy(tb+5,msg,27);
    else {
        tb[5]=(7<<1)|1;
        tb[6]=0xfe;
        memcpy(tb+7,msg+27,7);
    }
    return 0;
}
