// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/acquire.h"
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
    if (argc<3) return 1;
    void *mem=malloc(acq_bytes());
    struct acq *a=acq_init(mem,acq_bytes(),320);
    struct acq_target target;
    int8_t iq[2*ACQ_SAMPLES];
    int result=1;
    for (int i=2;i<argc;i++) {
        const char *name=strrchr(argv[i],'/');
        uint64_t tick=strtoull(name ? name+1 : argv[i],NULL,10);
        FILE *f=fopen(argv[i],"rb");
        if (!f) goto out;
        int ok=fread(iq,1,sizeof iq,f)==sizeof iq && fgetc(f)==EOF && !ferror(f);
        fclose(f);
        if (!ok) goto out;
        struct acq_lock lock;
        int rc=acq_push(a,iq,ACQ_SAMPLES,tick,&lock);
        if (rc && rc!=-ENODATA) goto out;
    }
    if (acq_verify(a) || acq_predict(a,strtoull(argv[1],NULL,10),&target)) goto out;
    printf("%u %u %" PRIu64 "\n",target.origin,target.slot,target.tick);
    result=0;
out:
    free(mem);
    return result;
}
