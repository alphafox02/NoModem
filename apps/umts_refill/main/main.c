// SPDX-License-Identifier: AGPL-3.0-or-later
// Radio-off S31 timing experiment. CPU access only, no window ownership changes.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "heap_memory_layout.h"
#include "umts/rach_message.h"
#include "umts/ccch.h"

#if !CONFIG_IDF_TARGET_ESP32S31
#error "The reserved memory range is S31-specific"
#endif
#define BASE 0x2f060000U
#define LIMIT 0x2f07f000U
SOC_RESERVE_MEMORY_REGION(BASE, LIMIT, sdr_banks);
enum { TRIALS=64, MHZ=CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, CYCLES=MHZ/16 };
_Static_assert(MHZ==320 && RACH_SLICE_MAX*4<=LIMIT-BASE,"check S31 clock and layout");
static uint32_t *const window=(uint32_t *)BASE;
static struct rach_slice plan[RACH_SLICES];
static uint32_t *source[RACH_SLICES];
static uint8_t phase[RACH_PHASE_BYTES];
static int32_t duration[RACH_SLICES][TRIALS],slack[RACH_SLICES][TRIALS];

static int compare(const void *a,const void *b)
{
    return *(const int32_t *)a-*(const int32_t *)b;
}

static int prepare(const uint8_t tb[RACH_TB_BYTES],uint32_t expected)
{
    if(rach_message(469,0,13,tb,RACH_TB_BYTES,phase,sizeof phase)) return -1;
    uint32_t digest=0;
    for(unsigned b=0;b<RACH_SLICES;b++) {
        if(rach_slice_plan(b,&plan[b]) || !plan[b].count ||
           plan[b].count>RACH_SLICE_MAX ||
           (b && plan[b].first<plan[b-1].first+plan[b-1].count)) return -2;
        if(!source[b]) source[b]=heap_caps_aligned_alloc(128,4*plan[b].count,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
        if(!source[b]) return -3;
        if(rach_render_slice(phase,100,plan[b].first,source[b],plan[b].count)!=(int)plan[b].count) return -4;
        for(unsigned j=0;j<plan[b].count;j++) digest=digest*131+source[b][j];
    }
    printf("RENDER digest=%08x\n",(unsigned)digest);
    return digest==expected ? 0 : -5;
}

// All deadlines are absolute. The next copy must wait until the preceding
// slice would have ended even when the preceding copy finished early.
static void run(unsigned trial,unsigned last)
{
    uint32_t origin=esp_cpu_get_cycle_count()+812u*MHZ;
    for(unsigned b=0;b<=last;b++) {
        uint32_t deadline=origin+plan[b].first*CYCLES;
        if(b) {
            uint32_t available=origin+(plan[b-1].first+plan[b-1].count)*CYCLES;
            while((int32_t)(esp_cpu_get_cycle_count()-available)<0) {}
        }
        uint32_t start=esp_cpu_get_cycle_count();
        memcpy(window,source[b],4*plan[b].count);
        __asm__ volatile ("fence rw,rw" ::: "memory");
        uint32_t done=esp_cpu_get_cycle_count();
        duration[b][trial]=(int32_t)(done-start);
        slack[b][trial]=(int32_t)(deadline-done);
    }
}

static int benchmark(const char *name)
{
    // Verify each destination after an untimed prefix, then measure without
    // touches to the destination between a simulated start and release.
    for(unsigned b=0;b<RACH_SLICES;b++) {
        run(0,b);
        if(memcmp(window,source[b],4*plan[b].count)) return -1;
        vTaskDelay(1);
    }
    unsigned missed=0;
    for(unsigned n=0;n<TRIALS;n++) {
        run(n,RACH_SLICES-1);
        int late=0;
        for(unsigned b=0;b<RACH_SLICES;b++) if(slack[b][n]<=0) late=1;
        missed+=late;
        vTaskDelay(1);
    }
    for(unsigned b=0;b<RACH_SLICES;b++) {
        qsort(duration[b],TRIALS,sizeof(int32_t),compare);
        qsort(slack[b],TRIALS,sizeof(int32_t),compare);
        printf("SLICE %s b=%u words=%u median_us=%.2f max_us=%.2f min_slack_us=%.2f\n",
            name,b,(unsigned)plan[b].count,duration[b][TRIALS/2]/(double)MHZ,
            duration[b][TRIALS-1]/(double)MHZ,slack[b][0]/(double)MHZ);
    }
    printf("CADENCE %s trials=%u missed=%u verified=%u\n",name,TRIALS,missed,RACH_SLICES);
    return 0;
}

void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(2000));
    printf("MEM_ONLY mhz=%u external=%zu\n",MHZ,heap_caps_get_total_size(MALLOC_CAP_SPIRAM));
    uint8_t tb[RACH_TB_BYTES];
    for(unsigned i=0;i<sizeof tb;i++) tb[i]=(uint8_t)(i*37u+13u);
    int64_t start=esp_timer_get_time();
    int rc=prepare(tb,0x8baa397eu);
    printf("PREP rc=%d us=%lld\n",rc,(long long)(esp_timer_get_time()-start));
    if(!rc) rc=benchmark("external");
    if(!rc) {
        uint32_t *head=heap_caps_aligned_alloc(128,4*plan[0].count,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
        if(head) {
            memcpy(head,source[0],4*plan[0].count);
            uint32_t *old=source[0];
            source[0]=head;
            rc=benchmark("internal_head");
            source[0]=old;
            heap_caps_free(head);
        } else printf("NO_INTERNAL_HEAD\n");
    }
    if(!rc) {
        // Synthetic input only. Reuse the same allocations after the baseline.
        char digits[15];
        for(unsigned j=0;j<sizeof digits;j++) digits[j]='0'+j%10;
        int bits=umts_ccch_registration(digits,sizeof digits,tb,sizeof tb);
        rc=bits==80 ? prepare(tb,0xa3ba997du) : -6;
        if(!rc) rc=benchmark("registration");
    }
    for(unsigned b=0;b<RACH_SLICES;b++) heap_caps_free(source[b]);
    printf("MEM_ONLY_DONE rc=%d\n",rc);
    fflush(stdout);
}
