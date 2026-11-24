# LAB Mechatronics: Linear Masses

Progetto di laboratorio di Mechatronics (Politecnico di Milano, Progetto 1) sul banco **Linear Masses** (ECP Model 210 con scheda **PoliArd**): una catena di 1, 2 o 3 carrelli collegati da molle, con il carrello 1 mosso da un motore DC tramite pignone e cremagliera.

Il lavoro è sviluppato in **MATLAB / Simulink** e segue tre fasi:

1. **Modellazione matematica** della catena massa-molla (1, 2 e 3 carrelli).
2. **Identificazione dei parametri** meccanici (masse, rigidezze, smorzamenti) ed elettrici (attuatore).
3. **Progetto e prova al banco dei controllori**: PID, pole placement, LQR, LQG (LQR + filtro di Kalman), LQG con stima dei disturbi e inseguimento di traiettoria, in configurazione collocata e non collocata.

---

## Struttura della repository

```
LAB MECHATRONICS UFFICIALE/
├── 1.Modellazione matematica/        Modelli matematici (PDF) per 1, 2 e 3 carrelli
├── 2.Identificazione parametri/
│   ├── Parametri meccanici/          Prove di decadimento libero -> masse e rigidezze
│   │   └── data_identification/      Dati delle prove (C<carrello>_S<molla>_w<pesi>_r<ripetizione>.mat)
│   └── Parametri elettrici/          Prove a gradini e sinusoidali -> R, Kf, Kv
│       └── data_electrical/          Dati delle prove (E0 offset, E1 gradini, E2 seni a varie frequenze)
├── 3.Controllers/
│   ├── 1 carrello/
│   │   ├── PID/
│   │   └── Pole Placement/
│   ├── 2 carrelli/
│   │   ├── Pole Placement/
│   │   ├── LQR/                      Collocato / Non Collocato
│   │   ├── LQG/                      Collocato / Non Collocato / Calcolo varianza
│   │   └── LQG + Traiettoria/        Collocato / Non Collocato
│   └── 3 carrelli/
│       ├── LQG/                      Collocato / Non Collocato
│       └── LQG Disturbances/         Collocato / Non Collocato (filtro di Kalman con stati di disturbo)
├── SPIEGAZIONI/                      Note di approfondimento (PDF) sull'identificazione
└── docs pc aula/                     Manuali Quanser/ECP, documentazione PoliArd e modello quick-start
```

Dentro le cartelle dei controllori, `Prove_laboratorio/` (o `Prove_traiettoria/`) raccoglie i risultati delle prove al banco: un file `.mat` per prova, i grafici `.png` con lo stesso nome e un registro `.xlsx` con una riga per prova.

---

## 1. Modellazione matematica

`1.Modellazione matematica/Modelli_matematici_Linear_Masses.pdf` è una guida di studio che ricava, passo per passo, i modelli della catena massa-molla:

- catena dei segnali e attuatore: dal duty cycle PWM alla tensione, circuito del motore, pignone e cremagliera, eliminazione della corrente (da cui nascono `Ku` e `c_eq`);
- equazioni del moto e funzioni di trasferimento per 1, 2 e 3 carrelli;
- ipotesi di modellazione e verifiche numeriche con i parametri identificati.

---

## 2. Identificazione dei parametri

### Parametri meccanici (`2.Identificazione parametri/Parametri meccanici/`)

Ogni prova isola un carrello collegato a un punto fisso con una sola molla (smorzatore rimosso, motore non pilotato) e ne registra il decadimento libero. Aggiungendo pesi in ottone noti, `1/ωn²` risulta lineare nella massa aggiunta: dalla regressione ai minimi quadrati si ricavano la rigidezza di ogni kit di molle e la massa equivalente di ogni carrello.

| File | Contenuto |
|---|---|
| `LM_procedura_identificazione_meccanica.pdf` | Procedura di prova (preparazione banco, calibrazione encoder, misura statica di k, decadimento libero, registro) |
| `LM_mech_identification.mlx` / `LM_mech_identification_script.m` | Elaborazione delle prove (Live Script e versione `.m`) |
| `LM_plot_regressione.m` | Regressione delle ampiezze picco-picco del decadimento libero per una prova (`nomeProva`) |
| `LM_mech_params.mat` | Parametri meccanici identificati |
| `data_identification/` | Dati grezzi. Nome file: `C1_S2_w13_r2.mat` = carrello 1, molla S2, pesi #1 e #3, ripetizione 2 |

### Parametri elettrici (`2.Identificazione parametri/Parametri elettrici/`)

Si identifica la legge che trasforma il comando `u` (duty cycle con segno, PWM a 490 Hz su bus a 24 V, saturato a ±0,5) nella forza sul carrello 1: resistenza di armatura `R`, caduta di tensione `Vb`, costante di forza `Kf` [N/A], costante di back-EMF `Kv` [V·s/m] e offset del sensore di corrente.

| File | Contenuto |
|---|---|
| `LM_procedura_identificazione_elettrica.pdf` | Procedura di prova e modifiche al modello Simulink quick-start |
| `LM_elec_identification.mlx` / `LM_elec_identification_script.m` | Elaborazione delle prove |
| `LM_plot_uStair.m`, `uStair.mat` | Comando a gradini usato nella prova E1 |
| `LM_elec_params.mat` | Parametri elettrici identificati |
| `LM_mech_params.mat` | Copia dei parametri meccanici (serve allo script elettrico) |
| `data_electrical/` | `E0_offset_*` (offset corrente), `E1_stair_S2_*` (gradini), `E2_sine_S2_f*` (seni da 0,5 a 8 Hz) |

Ordine consigliato: prima l'identificazione meccanica (produce `LM_mech_params.mat`), poi quella elettrica.

### Parametri usati negli script di controllo

Valori scritti nella sezione "Data" degli script di progetto dei controllori:

| Parametro | Valore | Descrizione |
|---|---|---|
| `R` | 0,698 Ω | Resistenza di armatura |
| `Kf` | 1,533 N/A | Costante di forza |
| `Kv` | 1,477 V·s/m | Costante di back-EMF |
| `Vdc` | 24 V | Tensione del bus |
| `m1`, `c1`, `k1` | 0,709 kg; 1,697 N·s/m; 306,4 N/m | Carrello 1 e molla telaio-carrello 1 |
| `m2`, `c2`, `k2` | 0,5445 kg; 0,9604 N·s/m; 683,49 N/m | Carrello 2 e molla carrello 1-carrello 2 |
| `m3`, `c3`, `k3` | 0,566 kg; 1,03 N·s/m; 224 N/m | Carrello 3 e molla carrello 2-carrello 3 |

Da questi si calcolano `cemf = Kf·Kv/R` (smorzamento dovuto alla back-EMF), `c1_eq = c1 + cemf` e `Ku = Vdc·Kf/R` (forza per unità di comando). Il tempo di campionamento dei controllori discreti è `Ts = 0,01 s`.

---

## 3. Controllori (`3.Controllers/`)

**Collocato** significa che si controlla la posizione del carrello attuato (x1). **Non collocato** significa che si controlla un carrello mosso solo attraverso le molle (x2 nel caso a 2 carrelli, x3 nel caso a 3 carrelli).

| Configurazione | Controllore | Script di progetto | Modelli Simulink | Script di salvataggio prova |
|---|---|---|---|---|
| 1 carrello | PID | `PID_molla1massa1_corrected.mlx` | `PID_massa1_molla1GIO2.slx` | `plot_prove.m` (grafico di una prova) |
| 1 carrello | Pole placement | `PolePlacement_massa1.m` | `PolePlacement_massa1.slx` | `salva_prova.m` |
| 2 carrelli | Pole placement | `PolePlacement_2masse.m` | `PolePlacement_2masse.slx`, `PolePlacement_2masse_VM.slx` | `salva_prova.m` |
| 2 carrelli | LQR collocato | `LQR_Collocato.m` | `LQR_Collocato_Real.slx`, `LQR_Collocato_VM.slx` | `salva_prova_LQR.m` |
| 2 carrelli | LQR non collocato | `LQR_NonCollocato.m` | `LQR_NonCollocato_Real.slx` | `salva_prova_LQR.m` |
| 2 carrelli | LQG collocato | `LQG_Collocato.m` | `LQG_Collocato_Real.slx`, `LQG_Collocato_VM.slx` | `salva_prova_LQG_col.m` |
| 2 carrelli | LQG non collocato | `LQG_NonCollocato.m` | `LQG_NonCollocato_Real.slx`, `LQG_NonCollocato_VM.slx` | `salva_prova_LQG_noncol.m` |
| 2 carrelli | LQG + traiettoria collocato | `LQG_Collocato_Traiettoria.m` | `LQG_Collocato_Traiettoria_Real.slx`, `..._VM.slx` | confronto in `Confronto_Traiettoria_C.mlx` |
| 2 carrelli | LQG + traiettoria non collocato | `LQG_NonCollocato_Traiettoria_v2.m` | `LQG_NonCollocato_Traiettoria_Real.slx`, `..._VM.slx` | confronto in `Confronto_Traiettoria_NC.mlx` |
| 3 carrelli | LQG collocato | `LQG_Collocato_3masse.m` | `LQR_Collocato_Real_3masse.slx`, `LQR_Collocato_VM_3masse.slx` | `salva_prova_LQG_col_3masse.m` |
| 3 carrelli | LQG non collocato | `LQG_NonCollocato_3masse.m` | `LQG_NonCollocato_Real_3masse.slx`, `..._VM_3masse.slx` | `salva_prova_LQG_noncol_3masse.m` |
| 3 carrelli | LQG con disturbi, collocato | `LQG_KBFdist_Collocato_3masse.m` | `LQG_KBFdist_Collocato_Real_3masse.slx`, `..._VM_3masse.slx` | `salva_prova_LQG_KBFdist_3masse.m` |
| 3 carrelli | LQG con disturbi, non collocato | `LQG_KBFdist_NonCollocato_3masse.m` | `LQG_KBFdist_NonCollocato_Real_3masse.slx`, `..._VM_3masse.slx` | `salva_prova_LQG_KBFdist_NC_3masse.m` |

I modelli `*_Real.slx` girano sul banco reale; i modelli `*_VM.slx` sono il **banchetto virtuale** (simulazione del modello identificato), usato per confrontare simulazione e misura.

### Note sui singoli controllori

- **LQR / LQG**: LQR con azione integrale (sul carrello inseguito) e feedforward `K_ff`; nell'LQG lo stato è stimato da un filtro di Kalman discreto (KBF). La cartella `LQG/Calcolo varianza/` contiene `CalcoloVarianzaEncoder.m` e il modello `LQR_CollocatoNOKalman_Real_Varianza.slx`, usati per stimare la varianza del rumore degli encoder a motore fermo.
- **LQG + traiettoria**: il riferimento è una traiettoria definita a segmenti, contenuta entro ±25 mm (corsa del banco circa ±30 mm). Nel caso non collocato la traiettoria è imposta su x2 e i seni hanno un inviluppo che rende il profilo continuo fino alla derivata quarta. Lo script calcola anche i margini di stabilità senza ritardo e con un campione di ritardo. `Guadagni LQR e filtro di Kalman — Linear Masses.pdf` e `Paragrafo_report_ritardo.md` documentano guadagni e robustezza al ritardo di attuazione. Gli script `plot_LQG_*_VIRTUALTraiettoria.m` simulano il banchetto virtuale e ne tracciano i risultati.
- **LQG Disturbances**: il filtro di Kalman è aumentato con stati di disturbo (forze incognite modellate come random walk) per stimare attriti e forze non modellate. Nel collocato c'è una forza sul carrello 1; nel non collocato una forza per ogni carrello (f1, f2, f3). La compensazione attiva (`useDistComp`) è opzionale. Dettagli in `3 carrelli/LQG Disturbances/Non Collocato/ISTRUZIONI_KBFdist_NC.md`.

---

## Come si esegue una prova al banco

Il flusso è lo stesso per tutti i controllori con script `salva_prova_*`:

1. Aprire MATLAB nella cartella del controllore ed eseguire lo **script di progetto** (es. `LQG_Collocato.m`): calcola guadagni e matrici del filtro (`K_pp`, `K_i`, `A_kbf_d`, `B_kbf_d`, ...) e li lascia nel workspace.
2. Aprire il modello **`*_Real.slx`**, impostare il riferimento ed eseguire la prova sul banco; al termine premere **STOP** (i dati dei blocchi To Workspace arrivano allo stop).
3. Eseguire lo **script `salva_prova_*`** corrispondente. In generale:
   - legge `x1_log`, `x2_log`, (`x3_log`), `u_log` e, se presente, `xhat_log` (stima del KBF);
   - simula il banchetto virtuale `*_VM.slx` con gli stessi guadagni, riferimento e durata;
   - calcola sovraelongazione, tempo di assestamento, errore a regime, |u| massimo e scarto RMS banco-VM;
   - salva in `Prove_laboratorio/` il file `.mat` della prova, i grafici `.png` e una riga nel registro `.xlsx`.
4. Non modificare lo script di progetto o il modello Simulink tra la prova e il salvataggio.

Per il pole placement, `salva_prova.m` riconosce in automatico le prove a gradino e quelle sinusoidali; per queste ultime misura guadagno e fase e li aggiunge a `registro_seno.xlsx`.

### Convenzione dei nomi dei file di prova

- Identificazione meccanica: `C<carrello>_S<molla>_w<pesi>_r<ripetizione>.mat` (es. `C2_S1_w13_r1.mat`).
- Identificazione elettrica: `E0_offset_rN`, `E1_stair_S2_rN`, `E2_sine_S2_f<frequenza>_rN` (es. `f2p5` = 2,5 Hz).
- PID: `PID_C1_S1_rN.mat` con il grafico `PID_C1_S1_rN_analysis.png`.
- Controllori: `<tag>_rNN_<data>.mat` + `.png` (es. `PP1_r01_2026-10-22.mat`, `PP2_sin0p50Hz_r19_2026-10-22.mat`). Il numero `rNN` è quello da riportare sul foglio delle prove.

---

## Documentazione di riferimento

- `SPIEGAZIONI/`: note sul decadimento libero per i parametri meccanici e sull'identificazione dei parametri elettrici del motore.
- `docs pc aula/Manuals Quanser/`: manuali ECP (Rectilinear Plant, RTWT), datasheet del motore DC, documentazione per gli studenti.
- `docs pc aula/PoliArd/`: introduzione alla PoliArd, I/O e schemi della scheda, modello di esempio.
- `docs pc aula/quick_start_linear_masses_poliard_v2.slx`: modello Simulink quick-start del banco, base per le prove di identificazione.

---

## Requisiti

- MATLAB e Simulink, con Control System Toolbox (gli script usano funzioni come `lqrd`, `ss2tf`, `dcgain`).
- Scheda PoliArd e banco Linear Masses per le prove reali (i modelli `*_VM.slx` funzionano anche senza banco).

## Note

- Alcuni commenti iniziali degli script citano nomi di file di versioni precedenti (es. `LQR_CollocatoKBF.m`, `LQR_Collocato_NoKalmanVM`) o script non presenti nella repository (es. `bode_misurato.m`, `salva_prova_seno_LQR.m`). Fanno fede i nomi dei file effettivamente presenti, elencati nella tabella dei controllori.
- Il `.gitignore` esclude solo i file temporanei di MATLAB/Simulink (autosave, cache `slprj/`, codice generato); `.m`, `.mlx`, `.slx`, `.mat`, `.png`, `.pdf`, `.xlsx` sono versionati.
