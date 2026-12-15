/* Kiem thu loi dieu khien tren may tinh (ngoai pham vi MISRA). */
#include <stdio.h>
#include "irr_ctrl.h"

/* Khong dung CHECK(): assert bi bo khi bien dich voi NDEBUG. */
static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); g_fail++; } } while (0)

static const irr_cfg_t CFG = {
    350U, 600U, 3000U, 90000U, 600000U, 240000U, 300U, 4U, false
};

static irr_out_t run(irr_ctx_t *c, uint32_t t, uint16_t soil, bool ok, uint16_t ma)
{
    irr_in_t  in = {0};
    irr_out_t out = {IRR_ST_IDLE, IRR_FAULT_NONE, false};
    in.now_ms = t; in.soil_x10 = soil; in.soil_ok = ok;
    in.pump_ma = ma; in.pump_ma_valid = (ma != 0U);
    irr_step(c, &in, &out);
    return out;
}

int main(void)
{
    irr_ctx_t c; irr_out_t o;
    uint32_t t; uint8_t maxp = 0U; bool reached = false;

    /* 1. dat kho -> bat dau xung, het xung -> ngam */
    irr_init(&c, &CFG, 0U);
    o = run(&c, 1000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_PULSE && o.pump_on);
    o = run(&c, 4000U, 300U, true, 300U);
    CHECK(o.state == IRR_ST_SOAK && !o.pump_on);

    /* 2. dat uot -> khong tuoi */
    irr_init(&c, &CFG, 0U);
    o = run(&c, 1000U, 500U, true, 0U);
    CHECK(o.state == IRR_ST_IDLE && !o.pump_on);

    /* 3. chay kho (dong thap) -> FAULT, bom tat, chi thoat khi xoa loi */
    irr_init(&c, &CFG, 0U);
    (void)run(&c, 1000U, 300U, true, 0U);
    o = run(&c, 2500U, 300U, true, 50U);
    CHECK(o.state == IRR_ST_FAULT && o.fault == IRR_FAULT_DRY_RUN && !o.pump_on);
    o = run(&c, 3000U, 300U, true, 300U);
    CHECK(o.state == IRR_ST_FAULT);
    irr_clear_fault(&c, 3500U);
    o = run(&c, 3600U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_COOLDOWN);

    /* 4. ket bom (dong cao) -> FAULT STALL */
    irr_init(&c, &CFG, 0U);
    (void)run(&c, 1000U, 300U, true, 0U);
    o = run(&c, 2500U, 300U, true, 800U);
    CHECK(o.state == IRR_ST_FAULT && o.fault == IRR_FAULT_STALL && !o.pump_on);

    /* 5. cam bien hong -> FAULT, hoi phuc tu dong khi cam bien tot */
    irr_init(&c, &CFG, 0U);
    o = run(&c, 1000U, 300U, false, 0U);
    CHECK(o.state == IRR_ST_FAULT && o.fault == IRR_FAULT_SOIL_SENSOR);
    o = run(&c, 2000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_COOLDOWN);

    /* 6. het ngan sach nuoc trong ngay -> khong bat dau; sang ngay moi thi tuoi lai */
    irr_init(&c, &CFG, 0U);
    c.pumped_today_ms = 240000U;
    o = run(&c, 1000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_IDLE && !o.pump_on);
    irr_new_day(&c);
    o = run(&c, 2000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_PULSE);

    /* 7. cau hinh sai -> FAULT ngay tu dau, khong the xoa */
    {
        const irr_cfg_t bad = {600U, 350U, 3000U, 1U, 1U, 1U, 300U, 4U, false};
        irr_init(&c, &bad, 0U);
        o = run(&c, 1000U, 300U, true, 0U);
        CHECK(o.state == IRR_ST_FAULT && o.fault == IRR_FAULT_CONFIG);
        irr_clear_fault(&c, 2000U);
        o = run(&c, 2100U, 300U, true, 0U);
        CHECK(o.state == IRR_ST_FAULT);
    }

    /* 8. het nuoc -> khong bat dau; het nuoc giua xung -> dung bom */
    irr_init(&c, &CFG, 0U);
    {
        irr_in_t in = {0}; irr_out_t out = {IRR_ST_IDLE, IRR_FAULT_NONE, false};
        in.now_ms = 1000U; in.soil_x10 = 300U; in.soil_ok = true; in.level_low = true;
        irr_step(&c, &in, &out);
        CHECK(out.state == IRR_ST_IDLE && !out.pump_on);
        in.level_low = false; in.now_ms = 2000U;
        irr_step(&c, &in, &out);
        CHECK(out.state == IRR_ST_PULSE);
        in.level_low = true; in.now_ms = 3000U;
        irr_step(&c, &in, &out);
        CHECK(out.state == IRR_ST_COOLDOWN && !out.pump_on);
    }

    /* 9. tuoi thu cong: dung 1 xung roi nghi, ke ca khi dat da du am */
    irr_init(&c, &CFG, 0U);
    {
        irr_in_t in = {0}; irr_out_t out = {IRR_ST_IDLE, IRR_FAULT_NONE, false};
        in.now_ms = 1000U; in.soil_x10 = 500U; in.soil_ok = true; in.manual_req = true;
        irr_step(&c, &in, &out);
        CHECK(out.state == IRR_ST_PULSE);
        in.manual_req = false; in.now_ms = 4000U;
        irr_step(&c, &in, &out);
        CHECK(out.state == IRR_ST_SOAK);
        in.now_ms = 94000U;
        irr_step(&c, &in, &out);
        CHECK(out.state == IRR_ST_COOLDOWN);
    }

    /* 10. dat luon kho: khong vuot so xung toi da, khong vuot ngan sach */
    irr_init(&c, &CFG, 0U);
    for (t = 1000U; t < 1000U + (93000U * 6U); t += 1000U) {
        o = run(&c, t, 300U, true, (o.pump_on) ? 300U : 0U);
        if (c.pulses > maxp) { maxp = c.pulses; }
        if (o.state == IRR_ST_COOLDOWN) { reached = true; break; }
    }
    CHECK(reached);
    CHECK(maxp == 4U);
    CHECK(c.pumped_today_ms <= CFG.daily_budget_ms);

    /* 11. bat buoc do dong: khong co so do dong khi bom -> FAULT CURRENT_SENSOR */
    {
        irr_cfg_t rc = CFG;
        rc.require_current = true;
        irr_init(&c, &rc, 0U);
        o = run(&c, 1000U, 300U, true, 0U);
        CHECK(o.state == IRR_ST_PULSE);
        o = run(&c, 2500U, 300U, true, 0U);          /* qua thoi gian on dinh, khong co dong */
        CHECK(o.state == IRR_ST_FAULT && o.fault == IRR_FAULT_CURRENT_SENSOR && !o.pump_on);
        irr_init(&c, &rc, 0U);
        (void)run(&c, 1000U, 300U, true, 0U);
        o = run(&c, 2500U, 300U, true, 300U);        /* co dong hop le -> tiep tuc bom */
        CHECK(o.state == IRR_ST_PULSE);
    }

    /* 12. het ngan sach giua xung -> dung bom, vuot toi da 1 chu ky dieu khien */
    irr_init(&c, &CFG, 0U);
    c.pumped_today_ms = CFG.daily_budget_ms - 1500U;
    o = run(&c, 1000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_PULSE);
    o = run(&c, 2000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_PULSE);
    o = run(&c, 3000U, 300U, true, 300U);
    CHECK(o.state == IRR_ST_COOLDOWN && !o.pump_on);
    CHECK(c.pumped_today_ms <= CFG.daily_budget_ms + 1000U);

    /* 13. millis() tran so (49,7 ngay) van tinh dung thoi gian xung */
    irr_init(&c, &CFG, 0xFFFFF000U);
    o = run(&c, 0xFFFFFC18U, 300U, true, 0U);         /* bat dau xung truoc khi tran */
    CHECK(o.state == IRR_ST_PULSE);
    o = run(&c, 0x00000400U, 300U, true, 300U);       /* sau tran ~2 s: van dang bom */
    CHECK(o.state == IRR_ST_PULSE);
    o = run(&c, 0x00000BD0U, 300U, true, 300U);       /* sau tran ~4 s: het xung */
    CHECK(o.state == IRR_ST_SOAK);

    /* 14. khoi phuc sau khoi dong lai: loi da khoa va ngan sach duoc giu */
    irr_init(&c, &CFG, 0U);
    irr_restore(&c, IRR_FAULT_DRY_RUN, 1000U, 0U);
    o = run(&c, 1000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_FAULT && o.fault == IRR_FAULT_DRY_RUN && !o.pump_on);
    CHECK(c.pumped_today_ms == 1000U);
    irr_init(&c, &CFG, 0U);
    irr_restore(&c, IRR_FAULT_NONE, CFG.daily_budget_ms, 0U);
    o = run(&c, 1000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_IDLE && !o.pump_on);
    irr_init(&c, &CFG, 0U);
    irr_restore(&c, IRR_FAULT_SOIL_SENSOR, 0U, 0U);   /* loi tu hoi phuc: khong khoa lai */
    o = run(&c, 1000U, 300U, true, 0U);
    CHECK(o.state == IRR_ST_PULSE);

    /* 15. ngan sach ngay = 0 hoac thoi gian nghi = 0 -> cau hinh sai */
    {
        irr_cfg_t z = CFG;
        z.daily_budget_ms = 0U;
        CHECK(!irr_cfg_valid(&z));
        z = CFG;
        z.cooldown_ms = 0U;
        CHECK(!irr_cfg_valid(&z));
        CHECK(irr_cfg_valid(&CFG));
        CHECK(!irr_cfg_valid(NULL));
    }

    if (g_fail != 0) {
        printf("THAT BAI: %d kiem tra khong dat\n", g_fail);
        return 1;
    }
    printf("OK: tat ca kiem thu dat\n");
    return 0;
}
