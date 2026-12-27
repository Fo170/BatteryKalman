// ============================================================
// verif_garde_capacite.cpp — vérifie la garde croisée v2.4.1
//
// Cas mesuré sur le Coulométre (23/11/2026) :
//   C_hat = 26,07 Ah (périmé, n_upd = 6)
//   capacité d'usure = 9,4 Ah  (SOH 36,2 %)
//   capacité réelle mesurée par campagne = 16 à 21 Ah
//
// AVANT v2.4.1 : getEffectiveCapacity() renvoyait 26,07 (C_hat prioritaire)
// APRÈS v2.4.1 : au-delà de 40 % d'écart avec le prior, c'est l'usure qui fait foi
// ============================================================
#include <cstdio>
#include <cmath>
#include <BatteryModels.h>
#include <BatteryKalman.h>

static int echecs = 0;
static void attendre(const char* quoi, float attendu, float obtenu, float tol) {
    bool ok = fabsf(attendu - obtenu) <= tol;
    printf("   [%s] %-52s attendu %7.2f  obtenu %7.2f\n",
           ok ? "OK" : "KO", quoi, attendu, obtenu);
    if (!ok) echecs++;
}

int main() {
    BatteryModel m(TECH_FLOODED, 6);
    SoCData sd; KalmanState2D ks;
    BatteryKalman k(&sd, &ks, &m, nullptr);

    printf("=== 1. Sans C_hat ni prior : repli nominal ===\n");
    printf("   getEffectiveCapacity() = %.2f Ah\n", k.getEffectiveCapacity());

    printf("\n=== 2. C_hat seul (26,07 Ah) : c'est lui qui fait foi ===\n");
    k.setCapacity(26.07f);
    attendre("C_hat seul", 26.07f, k.getEffectiveCapacity(), 0.01f);

    printf("\n=== 3. C_hat 26,07 + prior d'usure 9,4 (ecart 177 %%) ===\n");
    k.setCapacityPrior(9.4f, 0.40f);
    attendre("ecart > 40 %% -> l'USURE fait foi", 9.40f, k.getEffectiveCapacity(), 0.01f);

    printf("\n=== 4. C_hat proche du prior (ecart < 40 %%) : C_hat conserve ===\n");
    k.setCapacity(12.0f);          // 12 vs 9,4 -> ecart 28 %
    attendre("ecart < 40 %% -> C_hat conserve", 12.00f, k.getEffectiveCapacity(), 0.01f);

    printf("\n=== 5. setCapacity() injecte une capacite MESUREE ===\n");
    k.setCapacity(18.5f);          // valeur de la campagne
    attendre("capacite injectee", 18.50f, k.getCapacityPrior() > 0 ? k.getEffectiveCapacity() : -1.0f, 0.01f);
    printf("   (prior reste %.2f Ah — la garde ne s'applique plus : ecart 18,5 vs 9,4 = 97 %%)\n",
           k.getCapacityPrior());

    printf("\n=== 6. setCapacity() ignore les valeurs invalides ===\n");
    float avant = k.getEffectiveCapacity();
    k.setCapacity(0.0f);
    k.setCapacity(-5.0f);
    k.setCapacity(NAN);
    attendre("valeur inchangee apres 0 / -5 / NaN", avant, k.getEffectiveCapacity(), 0.01f);

    printf("\n%s (%d echec(s))\n", echecs ? "=== ECHEC ===" : "=== PASS ===", echecs);
    return echecs ? 1 : 0;
}
