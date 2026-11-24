# Report paragraph — actuation delay (short version, robustness check only)

> The values in square brackets are from my offline check. Replace them with the values printed by `LQRKBF_NonCollocato_Traiettoria_v2.m` and `LQRKBF_Collocato_Traiettoria.m` in MATLAB (lines "Margins without delay" and "Margins with 1 sample delay"), and with the bench result.

---

### Robustness to the actuation delay

The controller runs on the board with T_s = 10 ms. The command computed at step k reaches the motor after the computation time τ of the board. A step test showed that the motor current responds within the next sample, so 0 < τ < T_s. The controller was designed on the ZOH model without delay. Its robustness was then checked in the worst case τ = T_s, by adding one sample of delay (z⁻¹) to the loop gain broken at the plant input:

| Configuration | τ = 0 | τ = T_s (worst case) |
|---|---|---|
| Non-collocated (target x₂) | GM [8.5] dB, PM [53]° | GM [3.6] dB, PM [20]° |
| Collocated (target x₁) | GM [8.9] dB, PM [65]° | GM [7.9] dB, PM [53]° |

The closed loop remains stable in both configurations even with a full sample of delay. The collocated loop is barely affected. The non-collocated loop is more sensitive, because its crossover is close to the second resonance (≈ [9.4] Hz, where one sample of delay costs about 360·f_c·T_s ≈ [34]° of phase). Since the real delay is a fraction of T_s, the actual margins lie between the two columns. At the bench, the response was [bench: close to] the virtual bench without delay, which confirms that the delay is negligible for this controller.
