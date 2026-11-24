# 5. Presentazione – grafici per la presentazione finale

Script MATLAB che generano due famiglie di grafici per tutti i controllori provati al banco (PID, pole placement, LQR, LQG, LQG + traiettoria, LQG con stima dei disturbi; 1, 2 e 3 carrelli; collocato e non collocato). Tutti i grafici sono prodotti da MATLAB e salvati sia in `.png` (300 dpi) sia in `.pdf` vettoriale, pronto per le slide. Etichette dei grafici in inglese.

```
5.Presentazione/
├── common/                      funzioni condivise
│   ├── lm_controllers.m         ELENCO DEI CONTROLLORI e prova di laboratorio usata per ognuno
│   ├── lm_load_test.m           legge una prova (u e posizioni reali/VM, guadagni usati)
│   ├── lm_plant.m               modello lineare del banco (1, 2, 3 carrelli)
│   ├── lm_run_design.m          esegue uno script di progetto in un workspace isolato
│   └── lm_paths.m               percorsi della repository
├── Comando_u/
│   ├── plot_comando_u.m         >>> comando u: banco vs modello virtuale Simulink
│   ├── sim_vm.m                 simula il modello virtuale quando la sua u non è salvata nel .mat
│   ├── crea_VM.m                costruisce un VM a 2 carrelli da un modello di banco del repo
│   │                            (in una cartella temporanea del PC, fuori dal repo)
│   └── figures/                 output
└── Funzioni_trasferimento/
    ├── plot_funzioni_trasferimento.m   >>> Bode ad anello chiuso r -> x e r -> u
    └── figures/                 output
```

## Come si usa

Aprire lo script e premere **Run** (F5). Non serve nessuna variabile nel workspace: gli script leggono i `.mat` in `3.Controllers/.../Prove_laboratorio` e, dove servono, gli script di progetto. In testa a ogni script ci sono le impostazioni (`showIds` per scegliere i controllori, finestre temporali, formati di salvataggio).

Testato con MATLAB R2026b (Simulink e Control System Toolbox).

## 1. Comando u: banco vs modello virtuale (`Comando_u/plot_comando_u.m`)

Per ogni controllore: u registrata al banco (To Workspace `u_log` del modello `*_Real`) sovrapposta alla u del modello virtuale Simulink con gli stessi guadagni, riferimento e durata; sotto, la posizione del carrello inseguito. Nel titolo l'RMS di `u_banco - u_VM`.

- **u del VM già salvata nel `.mat`** (dagli script `salva_prova_*`): LQR collocato, LQG 2 e 3 carrelli, LQG + traiettoria, LQG con disturbi. Lo script la legge, non rilancia Simulink.
- **u del VM simulata dallo script** (nel `.mat` non c'è). Si usano solo file del repo: `crea_VM.m` copia il modello di banco e sostituisce il "Banchetto Reale" con il "Banchetto Virtuale" di `2 carrelli/LQR/Collocato/LQR_Collocato_VM.slx`, senza modificare gli originali. Il modello creato e le cache di Simulink finiscono in una cartella temporanea del PC (`tempdir`), non nel repo.
  - Pole placement 2 carrelli: VM costruito da `PolePlacement_2masse.slx` (stesso controllore delle prove: niente `K_ff`, riferimento nell'integratore), con i `K_aug` salvati nella prova. Il `PolePlacement_2masse_VM.slx` del repo non si può simulare: il suo banchetto virtuale non ha l'unit delay e Simulink si ferma per un loop algebrico.
  - LQR 2 carrelli non collocato: VM costruito da `LQR_NonCollocato_Real.slx`. I guadagni non sono salvati in `LQRNonColl.mat`: sono quelli dello script di progetto `LQR_NonCollocato.m` attuale.
- **Senza VM**: PID 1 carrello e Pole placement 1 carrello. Nel repo non c'è un modello virtuale a 1 carrello, quindi il grafico mostra solo la u del banco. Per il PID il riferimento non è salvato nei file: è ricavato dalla posizione finale (20 mm per r2–r4).

Output: `u_<controllore>.png/.pdf`, `u_all_controllers.png/.pdf` (riepilogo), `u_metrics.csv`.

## 2. Funzioni di trasferimento ad anello chiuso (`Funzioni_trasferimento/plot_funzioni_trasferimento.m`)

Per ogni controllore viene ricostruito l'anello chiuso **discreto** (Ts = 0,01 s) esattamente come gira sulla scheda, con i guadagni della stessa prova usata per i grafici di u: velocità dalla derivata discreta, integratore Forward Euler, filtro di Kalman discreto (`A_kbf_d`, `B_kbf_d`), `K_ff`. Per gli LQG le matrici `Ad`, `Bd` sono quelle salvate nella prova. Ingresso: riferimento r; uscite: posizioni dei carrelli e comando u. Il modello è lineare: niente saturazione, attrito coulombiano, quantizzazione. Opzione `includeDelay` per aggiungere il campione di ritardo di calcolo.

Figure:
- `bode_<controllore>` – modulo e fase di r → x di tutti i carrelli (inseguito in grassetto);
- `bode_col_vs_nc_<controllore>` – collocato vs non collocato: r → carrello inseguito e r → u;
- `bode_overview_1C/2C/3C` – tutti i controllori con lo stesso numero di carrelli;
- `bode_u_overview` – sforzo di controllo r → u di tutti i controllori;
- `tf_summary.csv` – stabilità, guadagno statico, banda a −3 dB, picco di risonanza.

Punti misurati sovrapposti alle curve:
- Pole placement 2 carrelli: guadagno e fase misurati al banco con le prove sinusoidali `PP2_sin*.mat` (stessi guadagni).
- LQG + traiettoria: guadagno e fase dei tratti sinusoidali della prova. Attenzione: la curva mostra **solo l'anello di retroazione** (riferimento nell'integratore e `K_ff` statico), perché con il feed-forward ideale della traiettoria x/r = 1; i punti misurati includono il feed-forward.

Nota: per l'LQG la funzione r → x coincide con quella del corrispondente LQR a stato misurato (principio di separazione: gli errori di stima non sono eccitati dal riferimento). Per questo LQG 3 carrelli collocato e LQG con disturbi collocato (compensazione `K_dist` disattivata) hanno la stessa curva.

## Prova rappresentativa di ogni controllore

Scelta in `common/lm_controllers.m` (campo `data`): tra le prove valide di ogni controllore, quella con l'RMS di `u_banco - u_VM` più basso su tutta la registrazione. Escluse come non valide, perché il VM era stato simulato con un riferimento diverso da quello del banco (RMS(x) circa 10 mm): `LQRnoncol_KBF_r01`, `LQG3col_r02`, `LQG3noncolKd_r01`. Per PID e Pole placement 1 carrello, che non hanno un VM nel repo, il criterio non si applica: la prova indicata è provvisoria. Per usare un'altra prova basta cambiare il nome del file in `lm_controllers.m`.

| Controllore | Prova |
|---|---|
| PID 1 carrello | `PID_C1_S1_r2` |
| Pole placement 1 carrello | `PP1_r13_2026-10-22` |
| Pole placement 2 carrelli | `PP2_r15_2026-10-22` (unica prova a gradino con x2 registrata) |
| LQR 2 carrelli collocato | `LQRcol_NoKF_r01_2026-10-29` |
| LQR 2 carrelli non collocato | `LQRNonColl` (unica registrazione) |
| LQG 2 carrelli collocato | `LQRcol_KBF_r08_2026-11-05` |
| LQG 2 carrelli non collocato | `LQRnoncol_KBF_r04_2026-11-05` |
| LQG + traiettoria collocato | `TrajC_r01_2026-11-05` |
| LQG + traiettoria non collocato | `TrajNC_r01_2026-11-05` |
| LQG 3 carrelli collocato | `LQG3col_r01_2026-11-19` (unica valida) |
| LQG 3 carrelli non collocato | `LQG3noncol_r02_2026-11-19` |
| LQG disturbi 3 carrelli collocato | `LQG3colKd_r01_2026-11-19` |
| LQG disturbi 3 carrelli non collocato | `LQG3noncolKd_r03_2026-11-19` |
