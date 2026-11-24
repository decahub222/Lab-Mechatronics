# LQG non collocato 3 masse (insegue x3) con filtro di Kalman aumentato (3 stati di disturbo)

Cartella: `Codici Momo/3 carrelli/LQG/NonCollocato_KBFdist`. I file di Momo in `Non Collocato` non sono stati modificati.

## Cosa cambia rispetto al collocato
Stessa idea (Exe_11, *input disturbance estimation*), ma con **una forza incognita per carrello**: x_A = [x; f1; f2; f3]. Nel non collocato contano gli attriti dei carrelli 2 e 3: sono mossi solo dalle molle, e una sola forza sul carrello 1 lasciava distorte le stime di v2 e v3.

Verifica offline sulle prove r01, r02 (carrelli fermi):

| | v̂1 | v̂2 | v̂3 |
|---|---|---|---|
| filtro attuale (6 stati) | 30 mm/s | 7.6 mm/s | 7.4 mm/s |
| 1 stato di disturbo (f1) | ≈ 0 | 4.6 mm/s | 7.4 mm/s |
| 3 stati di disturbo | ≈ 0 | ≈ 0 | ≈ 0 |

f̂ stimate in r01: −1.22 / −0.14 / −0.22 N (carrelli 1 / 2 / 3), uguali al bilancio delle forze.

## Pesi LQR
Quelli scelti da voi: dV = 0.5 / 5 / 5, dX = 0.05 / 0.05 / 0.01, dIntMax = 3.5e-3, **dUMax = 0.09**.

## Taratura e margini
`sigmaF = 0.0005` [N]: f̂ segue un salto in circa 0.2 s.

| | senza ritardo | 1 campione di ritardo |
|---|---|---|
| filtro attuale, stessi pesi | PM 51.3°, GM 10.1 dB | PM 34.1°, GM 6.8 dB |
| filtro aumentato, sigmaF 0.0005 | PM 48.1°, GM 10.2 dB | PM 30.8°, GM 6.3 dB |
| filtro aumentato, sigmaF 0.001 | PM 45.9°, GM 9.7 dB | PM 28.3°, GM 6.1 dB |

`useDistComp = false`: le f̂ sono solo stimate e registrate. Con `true` si compensa solo f1 (l'unico carrello attuato); controllare i margini stampati prima di usarlo.

## File
| File | Cosa fa |
|---|---|
| `LQG_KBFdist_NonCollocato_3masse.m` | copia dello script di Momo con il filtro a 9 stati; margini con il nuovo filtro |
| `build_KBFdist_NC_models.m` | crea `LQG_KBFdist_NonCollocato_VM_3masse.slx` e `..._Real_3masse.slx` dai modelli di Momo |
| `salva_prova_LQG_KBFdist_NC_3masse.m` | copia dello script di salvataggio (nomi modelli, filtro a 9 stati, f̂ salvate e graficate) |
| `Verifica_KBFdist_NC_offline.m` | rigioca vecchio e nuovo filtro su r01, r02: v̂ e f̂ dei tre carrelli contro le misure |

## Modifiche ai modelli Simulink (le fa `build_KBFdist_NC_models.m`)
1. Sottosistema **KBF**, Discrete State-Space: A = `A_kbf_d` (9x9), B = `B_kbf_d` (9x4), C = `C_kbf_d`, D = `D_kbf_d`, Initial condition = `zeros(size(A_kbf_d,1),1)`.
2. Dentro KBF: **Demux** `[6 3]`; uscita 1 (x̂) → `Out1` come prima; uscita 2 (f̂, 3 elementi) → nuovo outport `f_hat`.
3. Livello principale: uscita 2 di KBF → **To Workspace** `fhat_log` e → **Gain** `K_dist` (*Matrix(K\*u)*) → 4° ingresso di `Sum1` (`|++++`).

## Al banco
1. `LQG_KBFdist_NonCollocato_3masse.m`
2. `LQG_KBFdist_NonCollocato_Real_3masse` (Monitor & Tune); **stesso riferimento nel Constant del VM**.
3. `salva_prova_LQG_KBFdist_NC_3masse.m` → `Prove_laboratorio` di questa cartella, con il grafico delle tre f̂.
