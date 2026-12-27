// Reproduction autonome (g++) : fusion SoC de fuseSoC() — « le coulomb est la
// référence » (v1.7.2, 02/10/2026).
//
// Vérifie, pour chaque ChargeState, que SoC_fused suit bien la table d'alpha :
//   FLOAT 0.00 · REST_LONG 0.02 · REST 0.10 · BULK/ABSORPTION/DISCHARGE/UNKNOWN 1.00
// et — c'est LE point du correctif — que le résultat ne dépend PLUS de
// kalman->confidence (l'ancien `alpha_base * conf` en PHASE_COARSE faisait
// sauter le SoC d'une dizaine de % quand la confiance remontait).
//
// AVANT (v1.7.1) : BULK -> 0.95*80 + 0.05*94 = 80.70 (et ~92 en COARSE)
// APRES (v1.7.2) : BULK -> 80.00 (exactement SoC_coulomb)
//
// ⚠️ Mis à jour pour la loi v1.8.0 (rampe de repos + plafond 2 pts) : voir
//    alphaExpected() / fusedExpected() ci-dessous. Les attentes d'origine
//    (REST à alpha 0,10 fixe, sans plafond) décrivaient un comportement qui
//    n'existe plus.
//
// Compilation :
//   g++ -std=c++11 -I doc/_repro_mocks -I src -I ../CoulombsAh/src -o doc/_repro_fusion.exe doc/_repro_fusion.cpp
#include "Arduino.h"
#include "BatteryModels.h"
#include "CoulombsAh.h"
#include "BatteryKalman.h"

unsigned long g_millis = 0;

static SoCData soc; static KalmanState2D ks; static BatteryModel model; static Ah_GD coul;
static BatteryKalman bk(&soc, &ks, &model, &coul);

static int g_fail = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("  [KO] %s\n", msg); g_fail++; } \
    else { printf("  [OK] %s\n", msg); } \
} while (0)

// SoC_coulomb imposé, tension d'OCV imposée (via le mock `ocvOut`, pack).
static const float SOC_COUL = 80.0f;
static const float OCV_PACK = 12.625f;   // -> ocvToSoc = 94.0 % dans la table du mock

// ⚠️ v1.8.0 (D1 / D1 bis) — la loi de fusion a changé depuis ce repro :
//   • State_REST n'a plus un alpha fixe de 0,10 dès la première seconde : il
//     monte en RAMPE de 1,00 à 0,10 entre REST_FUSE_START_MS (5 min) et
//     REST_FUSE_FULL_MS (30 min) — la polarisation n'est pas relaxée en 1 s ;
//   • toute fusion partielle est PLAFONNÉE à ±REST_FUSE_MAX_DELTA_PCT (2 pts)
//     par rapport au compteur : le SoC ne saute plus, il converge.
// Le harnais avance donc l'horloge simulée (`g_millis`) et calcule l'attendu
// avec CETTE loi-là, sinon il teste une version qui n'existe plus.
static const unsigned long STEP_MS = 10000UL;   // 10 s entre échantillons

static float alphaExpected(ChargeState st, unsigned long hold_ms) {
    switch (st) {
        case State_FLOAT:     return 0.00f;
        case State_REST_LONG: return 0.02f;
        case State_REST:
            if (hold_ms < REST_FUSE_START_MS) return 1.00f;
            if (hold_ms < REST_FUSE_FULL_MS)
                return 1.00f - (1.00f - 0.10f) * (float)(hold_ms - REST_FUSE_START_MS)
                              / (float)(REST_FUSE_FULL_MS - REST_FUSE_START_MS);
            return 0.10f;
        default:              return 1.00f;
    }
}

static float fusedExpected(float alpha, float socCoul, float socV) {
    float f = alpha * socCoul + (1.0f - alpha) * socV;
    if (alpha > 0.0f && alpha < 1.0f) {
        if (f > socCoul + REST_FUSE_MAX_DELTA_PCT) f = socCoul + REST_FUSE_MAX_DELTA_PCT;
        if (f < socCoul - REST_FUSE_MAX_DELTA_PCT) f = socCoul - REST_FUSE_MAX_DELTA_PCT;
    }
    return f;
}

// Amène la machine à états dans `st`, y reste `hold_ms`, et rend le SoC publié.
static float fusedFor(ChargeState st, float confidence, unsigned long hold_ms = 0) {
    ks.confidence = confidence;

    // 1. Un état FRANC d'abord (BULK) : ré-arme state_entry_ms et repart d'une
    //    base propre, sans hériter de la durée du cas précédent.
    model.state = State_BULK;
    for (int i = 0; i < 2; i++) {
        g_millis += STEP_MS;
        soc.SoC_coulomb = SOC_COUL;
        bk.update(13.0f, 0.0f, 25.0f);
    }

    // 2. L'état visé, tenu `hold_ms` (+ la confirmation STATE_CONFIRM_MS).
    model.state = st;
    unsigned long total = hold_ms + 2 * STATE_CONFIRM_MS;
    for (unsigned long t = 0; t < total; t += STEP_MS) {
        g_millis += STEP_MS;
        soc.SoC_coulomb = SOC_COUL;
        bk.update(13.0f, 0.0f, 25.0f);
    }
    soc.SoC_coulomb = SOC_COUL;   // neutralise tout doSync() de l'amorçage
    g_millis += STEP_MS;
    bk.update(13.0f, 0.0f, 25.0f);
    return bk.getSoC();
}

int main() {
    model.useAuto = false;        // état forcé par le test
    model.ocvOut  = OCV_PACK;
    model.minV    = 10.0f;        // évite le cutoff basse tension
    ks.initialized = true;        // sinon fuseSoC() renvoie le SoC brut (Bootstrap)
    ks.confidence  = 0.50f;       // phase != BOOTSTRAP
    bk.begin();

    const float socV = model.ocvToSoc(OCV_PACK, 25.0f);
    printf("SoC_coulomb = %.2f %%   SoC_voltage = %.2f %%\n\n", SOC_COUL, socV);

    struct { ChargeState st; const char* name; unsigned long hold_ms; } cases[] = {
        { State_FLOAT,      "FLOAT",           0UL },
        { State_REST_LONG,  "REST_LONG",       0UL },
        { State_REST,       "REST (0 min)",    0UL },
        { State_REST,       "REST (30 min)",   1800000UL },
        { State_BULK,       "BULK",            0UL },
        { State_ABSORPTION, "ABSORPTION",      0UL },
        { State_DISCHARGE,  "DISCHARGE",       0UL },
        { State_UNKNOWN,    "UNKNOWN",         0UL },
    };

    for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); i++) {
        float alpha  = alphaExpected(cases[i].st, cases[i].hold_ms);
        float got    = fusedFor(cases[i].st, 0.50f, cases[i].hold_ms);
        float expect = fusedExpected(alpha, SOC_COUL, socV);
        printf("%-15s alpha=%.2f  attendu %6.2f  obtenu %6.2f\n",
               cases[i].name, alpha, expect, got);
        char msg[96];
        snprintf(msg, sizeof(msg), "%s : alpha=%.2f respecté", cases[i].name, alpha);
        CHECK(fabsf(got - expect) < 0.05f, msg);
    }

    printf("\nPlafond de correction par cycle (REST_FUSE_MAX_DELTA_PCT = %.1f pt) :\n",
           REST_FUSE_MAX_DELTA_PCT);
    {
        // REST_LONG : alpha 0,02 donnerait 0,02·80 + 0,98·94 = 93,72 ; le plafond
        // borne le déplacement à 80 + 2.
        float brut = 0.02f * SOC_COUL + 0.98f * socV;
        float got  = fusedFor(State_REST_LONG, 0.50f);
        printf("  REST_LONG brut %.2f -> publie %.2f\n", brut, got);
        CHECK(fabsf(got - (SOC_COUL + REST_FUSE_MAX_DELTA_PCT)) < 0.05f,
              "le SoC ne saute pas : il converge (plafond 2 pts)");
    }

    printf("\nIndépendance vis-à-vis de la confiance (le correctif) :\n");
    {
        const ChargeState sts[] = { State_BULK, State_DISCHARGE, State_ABSORPTION };
        for (unsigned i = 0; i < 3; i++) {
            float lo = fusedFor(sts[i], 0.05f);   // ex-PHASE_COARSE (conf < 0.30)
            float hi = fusedFor(sts[i], 0.99f);   // ex-PHASE_TRACK
            printf("  conf 0.05 -> %6.2f   conf 0.99 -> %6.2f\n", lo, hi);
            CHECK(fabsf(lo - hi) < 0.01f, "résultat identique quelle que soit la confiance");
        }
    }

    printf("\nCharge/décharge = SoC_coulomb exactement (avant : 0.95/0.97) :\n");
    {
        float b = fusedFor(State_BULK, 0.99f);
        float d = fusedFor(State_DISCHARGE, 0.99f);
        printf("  BULK %.4f   DISCHARGE %.4f   (SoC_coulomb %.4f)\n", b, d, SOC_COUL);
        CHECK(fabsf(b - SOC_COUL) < 1e-3f, "BULK : SoC_fused == SoC_coulomb");
        CHECK(fabsf(d - SOC_COUL) < 1e-3f, "DISCHARGE : SoC_fused == SoC_coulomb");
    }

    printf("\n=== %s (%d echec(s)) ===\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
