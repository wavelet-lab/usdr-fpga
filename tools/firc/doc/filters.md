# firc filter configurations

Specification of every configuration in the `CONFIGS` table of `fir_filters.py`, for the
`reconf_dsp_fir` filter chain (8 DSP tiles, 18-bit coefficients). The compiler and the layouts
are described in [firc.md](firc.md).

How to read the tables:

* **DC gain** is exactly 1.000000 for every configuration listed.
* **Passband** is the largest deviation from the DC gain over ±0.4 of the low sample rate
  (the output rate of a decimator, the input rate of an interpolator), as minimum / maximum.
* **Worst alias / image** is the smallest attenuation anywhere from 0.6 of the low sample rate
  up to the Nyquist frequency of the high rate, relative to DC. It covers every frequency
  there, not only the bands that fold onto the passband.
* **Grade** is the `grade` flag of the configuration in `fir_filters.py`. `std`: meets all
  the default requirements (passband within about ±0.003 dB, at least 90.7 dB, 8 tiles or
  fewer). `rej`: cannot meet them, keeps the rejection high and gives up passband flatness.
  `flat`: cannot meet them, keeps the passband flat and gives up rejection.
  One exception: `i12x` is graded `std` with 89.9 dB, 0.8 dB short of the requirement and
  otherwise within it.
* **Tiles** is the number of DSP tiles the compiled program uses at the default clock ratio.
  It is the same on 7-series and UltraScale for every configuration. A slower input needs
  fewer tiles.
* **Same binary on 7-series and UltraScale** says whether the program compiled for the two
  families at the default clock ratio is byte-identical, so that one table serves both. Where
  it says "no", a multi-tile stage uses the three-input add of the UltraScale DSP and a
  different layout on 7-series; the filter response and the tile count are still the same.
* **Chain** lists the stages in signal order, first stage first. Stage names are the keys of
  the `FILTERS` table.

The figures are computed from the integer coefficients of the stages. Every configuration
compiles into 8 tiles or fewer on both families.

## Decimators

Default clock ratio: the input runs at the tile clock (`fin = fdsp`).

| Filter name | Passband (±0.4 f_out, dB) | Worst alias (≥ 0.6 f_out) | Grade | Tiles | Same binary on 7-series and UltraScale | Chain |
|---|---|---|---|---|---|---|
| `2x` | -0.0002 / +0.0002 | 92.2 dB | std | 8 | no | `dec2_59` |
| `3x` | -0.42 / +0.40 | 90.3 dB | rej | 8 | yes | `dec3_48` |
| `3xF` | -0.10 / +0.10 | 79.4 dB | flat | 8 | yes | `dec3_48f` |
| `4x` | -0.0003 / +0.0002 | 91.6 dB | std | 7 | no | `dec2_1` → `dec2_59` |
| `5x` | -0.42 / +0.40 | 88.5 dB | rej | 8 | yes | `dec5_80` |
| `5xF` | -0.10 / +0.10 | 78.3 dB | flat | 8 | yes | `dec5_80f` |
| `6x` | -0.0026 / +0.0021 | 91.5 dB | std | 8 | no | `dec3_0` → `dec2_59` |
| `7x` | -0.43 / +0.41 | 85.8 dB | rej | 8 | yes | `dec7_110` |
| `7xF` | -0.10 / +0.10 | 75.8 dB | flat | 8 | yes | `dec7_110f` |
| `8x` | -0.0005 / +0.0003 | 91.3 dB | std | 6 | no | `dec2_2` → `dec2_1` → `dec2_59` |
| `9x` | -0.13 / +0.13 | 91.2 dB | rej | 8 | no | `dec3_9m` → `dec3_9l` |
| `9xF` | -0.03 / +0.03 | 80.0 dB | flat | 8 | no | `dec3_9fm` → `dec3_9fl` |
| `10x` | -0.0018 / +0.0019 | 92.3 dB | std | 7 | yes | `dec5_0` → `dec2_59` |
| `12x` | -0.0011 / +0.0008 | 92.2 dB | std | 6 | no | `dec3_1` → `dec2_1` → `dec2_59` |
| `14x` | -0.0015 / +0.0017 | 91.6 dB | std | 7 | yes | `dec7_0` → `dec2_59` |
| `15x` | -0.42 / +0.40 | 90.7 dB | rej | 8 | yes | `dec5_0` → `dec3_48` |
| `16x` | -0.0007 / +0.0001 | 91.4 dB | std | 5 | no | `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `18x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | no | `dec3_1` → `dec3_0` → `dec2_59` |
| `20x` | -0.0010 / +0.0008 | 91.1 dB | std | 5 | no | `dec5_1` → `dec2_1` → `dec2_59` |
| `24x` | -0.0009 / +0.0002 | 92.2 dB | std | 5 | no | `dec3_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `25x` | -0.42 / +0.40 | 88.5 dB | rej | 8 | no | `dec5_1` → `dec5_80` |
| `27x` | -0.06 / +0.06 | 91.0 dB | rej | 8 | no | `dec3_2` → `dec3_eqm` → `dec3_eql` |
| `28x` | -0.0008 / +0.0007 | 92.2 dB | std | 6 | yes | `dec7_1` → `dec2_1` → `dec2_59` |
| `30x` | -0.0021 / +0.0029 | 92.5 dB | std | 5 | no | `dec5_1` → `dec3_0` → `dec2_59` |
| `32x` | -0.0007 / +0.0001 | 92.2 dB | std | 6 | no | `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `36x` | -0.0012 / +0.0008 | 92.3 dB | std | 5 | no | `dec3_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `40x` | -0.0003 / +0.0010 | 92.2 dB | std | 6 | no | `dec5_1` → `dec2_2` → `dec2_1` → `dec2_59` |
| `42x` | -0.0022 / +0.0028 | 92.4 dB | std | 6 | yes | `dec7_1` → `dec3_0` → `dec2_59` |
| `48x` | -0.0007 / +0.0001 | 92.2 dB | std | 6 | no | `dec3_2` → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `50x` | -0.0019 / +0.0018 | 92.9 dB | std | 7 | no | `dec5_2` → `dec5_0` → `dec2_59` |
| `54x` | -0.0021 / +0.0030 | 92.5 dB | std | 5 | no | `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `56x` | -0.0005 / +0.0002 | 92.2 dB | std | 5 | no | `dec7_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `60x` | -0.0012 / +0.0008 | 92.3 dB | std | 5 | no | `dec5_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `64x` | -0.0007 / +0.0001 | 92.2 dB | std | 7 | no | `dec2_2` ×4 → `dec2_1` → `dec2_59` |
| `70x` | -0.0018 / +0.0019 | 92.9 dB | std | 7 | no | `dec7_2` → `dec5_0` → `dec2_59` |
| `72x` | -0.0008 / +0.0002 | 92.2 dB | std | 6 | no | `dec3_2` ×2 → `dec2_2` → `dec2_1` → `dec2_59` |
| `80x` | -0.0006 / +0.0003 | 92.2 dB | std | 7 | no | `dec5_1` → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `84x` | -0.0010 / +0.0009 | 92.3 dB | std | 5 | no | `dec7_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `90x` | -0.0021 / +0.0030 | 92.5 dB | std | 5 | no | `dec5_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `96x` | -0.0007 / +0.0001 | 92.2 dB | std | 7 | no | `dec3_2` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `98x` | -0.0014 / +0.0019 | 92.0 dB | std | 8 | no | `dec7_2` → `dec7_0` → `dec2_59` |
| `100x` | -0.0009 / +0.0008 | 91.5 dB | std | 5 | no | `dec5_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `108x` | -0.0012 / +0.0008 | 92.3 dB | std | 6 | no | `dec3_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `112x` | -0.0006 / +0.0002 | 92.2 dB | std | 6 | no | `dec7_2` → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `120x` | -0.0008 / +0.0002 | 92.2 dB | std | 6 | no | `dec5_2` → `dec3_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `125x` | -0.42 / +0.40 | 88.5 dB | rej | 8 | no | `dec5_2` → `dec5_1` → `dec5_80` |
| `126x` | -0.0020 / +0.0030 | 92.5 dB | std | 5 | no | `dec7_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `128x` | -0.0007 / +0.0001 | 92.2 dB | std | 8 | no | `dec2_2` ×5 → `dec2_1` → `dec2_59` |
| `140x` | -0.0009 / +0.0008 | 91.5 dB | std | 5 | no | `dec7_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `144x` | -0.0006 / +0.0001 | 92.2 dB | std | 7 | no | `dec3_2` ×2 → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `150x` | -0.0021 / +0.0029 | 92.5 dB | std | 5 | no | `dec5_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `160x` | -0.0007 / +0.0001 | 92.2 dB | std | 7 | no | `dec5_2` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `162x` | -0.0021 / +0.0030 | 92.5 dB | std | 6 | no | `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `168x` | -0.0008 / +0.0002 | 92.2 dB | std | 6 | no | `dec7_2` → `dec3_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `180x` | -0.0012 / +0.0008 | 92.3 dB | std | 6 | no | `dec5_2` → `dec3_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `192x` | -0.0007 / +0.0001 | 92.2 dB | std | 8 | no | `dec3_2` → `dec2_2` ×4 → `dec2_1` → `dec2_59` |
| `196x` | -0.0007 / +0.0007 | 92.2 dB | std | 8 | no | `dec7_2` → `dec7_1` → `dec2_1` → `dec2_59` |
| `200x` | -0.0003 / +0.0010 | 92.2 dB | std | 6 | no | `dec5_2` → `dec5_1` → `dec2_2` → `dec2_1` → `dec2_59` |
| `210x` | -0.0021 / +0.0029 | 92.5 dB | std | 5 | no | `dec7_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `216x` | -0.0008 / +0.0002 | 92.2 dB | std | 7 | no | `dec3_2` ×3 → `dec2_2` → `dec2_1` → `dec2_59` |
| `224x` | -0.0007 / +0.0001 | 92.2 dB | std | 7 | no | `dec7_2` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `240x` | -0.0006 / +0.0001 | 92.2 dB | std | 7 | no | `dec5_2` → `dec3_2` → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `250x` | -0.0018 / +0.0018 | 92.9 dB | std | 8 | no | `dec5_2` ×2 → `dec5_0` → `dec2_59` |
| `252x` | -0.0012 / +0.0008 | 92.3 dB | std | 6 | no | `dec7_2` → `dec3_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `256x` | -0.0007 / +0.0001 | 92.2 dB | std | 8 | yes | `dec2_3` → `dec2_2` ×5 → `dec2_1` → `dec2_59` |
| `270x` | -0.0021 / +0.0030 | 92.5 dB | std | 6 | no | `dec5_2` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `280x` | -0.0004 / +0.0002 | 92.2 dB | std | 6 | no | `dec5_2` → `dec7_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `288x` | -0.0007 / +0.0001 | 92.2 dB | std | 8 | no | `dec3_2` ×2 → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `294x` | -0.0022 / +0.0028 | 92.5 dB | std | 8 | no | `dec7_2` → `dec7_1` → `dec3_0` → `dec2_59` |
| `300x` | -0.0011 / +0.0008 | 92.3 dB | std | 6 | no | `dec5_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `320x` | -0.0010 / +0.0001 | 91.6 dB | std | 6 | yes | `dec4_p` → `dec5_2` → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `324x` | -0.0012 / +0.0008 | 92.3 dB | std | 7 | no | `dec3_2` ×3 → `dec3_1` → `dec2_1` → `dec2_59` |
| `336x` | -0.0017 / +0.0007 | 92.3 dB | std | 5 | yes | `dec4_p` → `dec7_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `350x` | -0.0018 / +0.0018 | 92.9 dB | std | 8 | no | `dec7_2` → `dec5_2` → `dec5_0` → `dec2_59` |
| `360x` | -0.0022 / +0.0025 | 92.5 dB | std | 5 | yes | `dec4_p` → `dec5_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `378x` | -0.0021 / +0.0030 | 92.5 dB | std | 6 | no | `dec7_2` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `384x` | -0.0010 / +0.0001 | 92.2 dB | std | 7 | yes | `dec4_p` → `dec3_2` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `392x` | -0.0004 / +0.0002 | 92.2 dB | std | 6 | no | `dec7_2` ×2 → `dec2_2` → `dec2_1` → `dec2_59` |
| `400x` | -0.0014 / +0.0007 | 91.5 dB | std | 5 | yes | `dec4_p` → `dec5_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `420x` | -0.0011 / +0.0008 | 92.3 dB | std | 6 | no | `dec7_2` → `dec5_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `432x` | -0.0016 / +0.0007 | 92.3 dB | std | 6 | yes | `dec4_p` → `dec3_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `448x` | -0.0008 / +0.0001 | 92.2 dB | std | 6 | yes | `dec4_p` → `dec7_2` → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `450x` | -0.0020 / +0.0030 | 92.5 dB | std | 6 | no | `dec5_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `480x` | -0.0011 / +0.0001 | 92.2 dB | std | 6 | yes | `dec4_p` → `dec5_1` → `dec3_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `486x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | no | `dec3_2` ×3 → `dec3_1` → `dec3_0` → `dec2_59` |
| `490x` | -0.0017 / +0.0020 | 92.9 dB | std | 8 | no | `dec7_2` ×2 → `dec5_0` → `dec2_59` |
| `500x` | -0.0009 / +0.0008 | 91.5 dB | std | 6 | no | `dec5_2` ×2 → `dec5_1` → `dec2_1` → `dec2_59` |
| `504x` | -0.0021 / +0.0028 | 92.5 dB | std | 5 | yes | `dec4_p` → `dec7_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `512x` | -0.0009 / +0.0001 | 92.2 dB | std | 8 | yes | `dec4_p` → `dec2_2` ×5 → `dec2_1` → `dec2_59` |
| `540x` | -0.0012 / +0.0008 | 92.3 dB | std | 7 | no | `dec5_2` → `dec3_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `560x` | -0.0011 / +0.0007 | 91.5 dB | std | 5 | yes | `dec4_p` → `dec7_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `576x` | -0.0008 / +0.0001 | 92.2 dB | std | 7 | yes | `dec4_p` → `dec3_2` ×2 → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `588x` | -0.0010 / +0.0009 | 92.3 dB | std | 6 | no | `dec7_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `600x` | -0.0022 / +0.0028 | 92.5 dB | std | 5 | yes | `dec4_p` → `dec5_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `630x` | -0.0020 / +0.0030 | 92.5 dB | std | 6 | no | `dec7_2` → `dec5_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `640x` | -0.0008 / +0.0001 | 92.2 dB | std | 7 | yes | `dec4_p` → `dec5_1` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `648x` | -0.0021 / +0.0028 | 92.5 dB | std | 6 | yes | `dec4_p` → `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `672x` | -0.0017 / +0.0007 | 91.5 dB | std | 5 | yes | `dec8_p` → `dec7_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `700x` | -0.0009 / +0.0008 | 91.5 dB | std | 6 | no | `dec7_2` → `dec5_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `720x` | -0.0022 / +0.0025 | 92.5 dB | std | 5 | yes | `dec8_p` → `dec5_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `750x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | no | `dec5_2` ×2 → `dec5_1` → `dec3_0` → `dec2_59` |
| `756x` | -0.0012 / +0.0008 | 92.3 dB | std | 7 | no | `dec7_2` → `dec3_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `768x` | -0.0009 / +0.0001 | 92.2 dB | std | 7 | yes | `dec8_p` → `dec3_2` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `784x` | -0.0006 / +0.0002 | 92.2 dB | std | 7 | no | `dec7_2` ×2 → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `800x` | -0.0013 / +0.0007 | 91.5 dB | std | 5 | yes | `dec8_p` → `dec5_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `810x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | no | `dec5_2` → `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `840x` | -0.0021 / +0.0029 | 92.5 dB | std | 5 | yes | `dec4_p` → `dec7_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `864x` | -0.0016 / +0.0007 | 92.3 dB | std | 6 | yes | `dec8_p` → `dec3_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `882x` | -0.0020 / +0.0030 | 92.5 dB | std | 6 | no | `dec7_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `896x` | -0.0008 / +0.0001 | 92.2 dB | std | 6 | yes | `dec8_p` → `dec7_2` → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `900x` | -0.0012 / +0.0008 | 92.3 dB | std | 7 | no | `dec5_2` ×2 → `dec3_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `960x` | -0.0011 / +0.0001 | 92.2 dB | std | 6 | yes | `dec8_p` → `dec5_1` → `dec3_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `972x` | -0.0012 / +0.0008 | 92.3 dB | std | 8 | no | `dec3_2` ×4 → `dec3_1` → `dec2_1` → `dec2_59` |
| `980x` | -0.0008 / +0.0008 | 91.5 dB | std | 6 | no | `dec7_2` ×2 → `dec5_1` → `dec2_1` → `dec2_59` |
| `1000x` | -0.0003 / +0.0010 | 92.2 dB | std | 7 | no | `dec5_2` ×2 → `dec5_1` → `dec2_2` → `dec2_1` → `dec2_59` |
| `1008x` | -0.0021 / +0.0028 | 92.5 dB | std | 5 | yes | `dec8_p` → `dec7_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `1024x` | -0.0009 / +0.0001 | 92.2 dB | std | 8 | yes | `dec8_p` → `dec2_2` ×5 → `dec2_1` → `dec2_59` |
| `1050x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | no | `dec7_2` → `dec5_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `1080x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | yes | `dec4_p` → `dec5_2` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `1120x` | -0.0011 / +0.0007 | 91.5 dB | std | 5 | yes | `dec8_p` → `dec7_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `1134x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | no | `dec7_2` → `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `1152x` | -0.0008 / +0.0001 | 92.2 dB | std | 7 | yes | `dec8_p` → `dec3_2` ×2 → `dec2_2` ×2 → `dec2_1` → `dec2_59` |
| `1176x` | -0.0008 / +0.0002 | 92.2 dB | std | 7 | no | `dec7_2` ×2 → `dec3_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `1200x` | -0.0022 / +0.0028 | 92.5 dB | std | 5 | yes | `dec8_p` → `dec5_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `1260x` | -0.0012 / +0.0008 | 92.3 dB | std | 7 | no | `dec7_2` → `dec5_2` → `dec3_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `1280x` | -0.0008 / +0.0001 | 92.2 dB | std | 7 | yes | `dec8_p` → `dec5_1` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `1296x` | -0.0021 / +0.0028 | 92.5 dB | std | 6 | yes | `dec8_p` → `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `1344x` | -0.0017 / +0.0007 | 91.3 dB | std | 5 | yes | `dec16_p` → `dec7_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `1350x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | no | `dec5_2` ×2 → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `1400x` | -0.0004 / +0.0002 | 92.2 dB | std | 7 | no | `dec5_2` ×2 → `dec7_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `1440x` | -0.0022 / +0.0025 | 92.5 dB | std | 5 | yes | `dec16_p` → `dec5_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `1458x` | -0.0021 / +0.0030 | 92.5 dB | std | 8 | no | `dec3_2` ×4 → `dec3_1` → `dec3_0` → `dec2_59` |
| `1470x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | no | `dec7_2` ×2 → `dec5_1` → `dec3_0` → `dec2_59` |
| `1500x` | -0.0011 / +0.0008 | 92.3 dB | std | 7 | no | `dec5_2` ×3 → `dec3_1` → `dec2_1` → `dec2_59` |
| `1512x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | yes | `dec4_p` → `dec7_2` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `1536x` | -0.0009 / +0.0001 | 92.2 dB | std | 7 | yes | `dec16_p` → `dec3_2` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `1568x` | -0.0005 / +0.0002 | 92.2 dB | std | 6 | yes | `dec4_p` → `dec7_2` ×2 → `dec2_2` → `dec2_1` → `dec2_59` |
| `1600x` | -0.0013 / +0.0007 | 91.5 dB | std | 5 | yes | `dec16_p` → `dec5_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `1620x` | -0.0012 / +0.0008 | 92.3 dB | std | 8 | no | `dec5_2` → `dec3_2` ×3 → `dec3_1` → `dec2_1` → `dec2_59` |
| `1680x` | -0.0021 / +0.0029 | 92.5 dB | std | 5 | yes | `dec8_p` → `dec7_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `1728x` | -0.0022 / +0.0027 | 92.5 dB | std | 6 | yes | `dec16_p` → `dec2_3` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `1764x` | -0.0012 / +0.0008 | 92.3 dB | std | 7 | no | `dec7_2` ×2 → `dec3_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `1792x` | -0.0008 / +0.0002 | 92.2 dB | std | 6 | yes | `dec16_p` → `dec2_3` → `dec7_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `1800x` | -0.0021 / +0.0030 | 92.5 dB | std | 6 | yes | `dec4_p` → `dec5_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `1890x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | no | `dec7_2` → `dec5_2` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `1920x` | -0.0014 / +0.0008 | 92.3 dB | std | 6 | yes | `dec16_p` → `dec2_3` → `dec5_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `1944x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | yes | `dec4_p` → `dec3_2` ×3 → `dec3_1` → `dec3_0` → `dec2_59` |
| `1960x` | -0.0004 / +0.0002 | 92.2 dB | std | 7 | no | `dec7_2` → `dec5_2` → `dec7_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `2000x` | -0.0009 / +0.0008 | 91.5 dB | std | 6 | yes | `dec4_p` → `dec5_2` ×2 → `dec5_1` → `dec2_1` → `dec2_59` |
| `2016x` | -0.0021 / +0.0028 | 92.5 dB | std | 5 | yes | `dec16_p` → `dec7_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `2048x` | -0.0009 / +0.0001 | 92.2 dB | std | 8 | yes | `dec16_p` → `dec2_2` ×5 → `dec2_1` → `dec2_59` |
| `2100x` | -0.0011 / +0.0008 | 92.3 dB | std | 7 | no | `dec7_2` → `dec5_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `2160x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | yes | `dec8_p` → `dec5_2` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `2240x` | -0.0011 / +0.0007 | 91.5 dB | std | 5 | yes | `dec16_p` → `dec7_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `2250x` | -0.0020 / +0.0030 | 92.5 dB | std | 7 | no | `dec5_2` ×3 → `dec3_1` → `dec3_0` → `dec2_59` |
| `2268x` | -0.0012 / +0.0008 | 92.3 dB | std | 8 | no | `dec7_2` → `dec3_2` ×3 → `dec3_1` → `dec2_1` → `dec2_59` |
| `2304x` | -0.0010 / +0.0001 | 92.2 dB | std | 7 | yes | `dec16_p` → `dec2_3` → `dec3_2` ×2 → `dec2_2` → `dec2_1` → `dec2_59` |
| `2352x` | -0.0010 / +0.0009 | 92.3 dB | std | 6 | yes | `dec4_p` → `dec7_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `2400x` | -0.0022 / +0.0028 | 92.5 dB | std | 5 | yes | `dec16_p` → `dec5_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `2430x` | -0.0021 / +0.0030 | 92.5 dB | std | 8 | no | `dec5_2` → `dec3_2` ×3 → `dec3_1` → `dec3_0` → `dec2_59` |
| `2500x` | -0.0009 / +0.0008 | 91.5 dB | std | 7 | no | `dec5_2` ×3 → `dec5_1` → `dec2_1` → `dec2_59` |
| `2520x` | -0.0021 / +0.0030 | 92.5 dB | std | 6 | yes | `dec4_p` → `dec7_2` → `dec5_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `2560x` | -0.0033 / +0.0000 | 92.2 dB | std | 6 | yes | `dec16_p` → `dec4_p3` → `dec5_1` → `dec2_2` → `dec2_1` → `dec2_59` |
| `2592x` | -0.0021 / +0.0028 | 92.5 dB | std | 6 | yes | `dec16_p` → `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `2646x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | no | `dec7_2` ×2 → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `2688x` | -0.0012 / +0.0008 | 92.3 dB | std | 6 | yes | `dec16_p` → `dec2_3` → `dec7_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `2700x` | -0.0012 / +0.0008 | 92.3 dB | std | 8 | no | `dec5_2` ×2 → `dec3_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `2744x` | -0.0004 / +0.0002 | 92.2 dB | std | 7 | no | `dec7_2` ×3 → `dec2_2` → `dec2_1` → `dec2_59` |
| `2800x` | -0.0009 / +0.0008 | 91.5 dB | std | 6 | yes | `dec4_p` → `dec7_2` → `dec5_2` → `dec5_1` → `dec2_1` → `dec2_59` |
| `2880x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | yes | `dec16_p` → `dec2_3` → `dec5_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `2940x` | -0.0011 / +0.0008 | 92.3 dB | std | 7 | no | `dec7_2` ×2 → `dec5_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `3000x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | yes | `dec4_p` → `dec5_2` ×2 → `dec5_1` → `dec3_0` → `dec2_59` |
| `3024x` | -0.0021 / +0.0029 | 92.5 dB | std | 6 | yes | `dec8_p` → `dec7_2` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `3072x` | -0.0008 / +0.0001 | 92.2 dB | std | 8 | yes | `dec16_p` → `dec2_3` → `dec3_2` → `dec2_2` ×3 → `dec2_1` → `dec2_59` |
| `3136x` | -0.0005 / +0.0002 | 92.2 dB | std | 6 | yes | `dec8_p` → `dec7_2` ×2 → `dec2_2` → `dec2_1` → `dec2_59` |
| `3150x` | -0.0020 / +0.0030 | 92.5 dB | std | 7 | no | `dec7_2` → `dec5_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `3200x` | -0.0003 / +0.0009 | 92.2 dB | std | 6 | yes | `dec16_p` → `dec5_2` → `dec5_1` → `dec2_2` → `dec2_1` → `dec2_59` |
| `3240x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | yes | `dec4_p` → `dec5_2` → `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `3360x` | -0.0021 / +0.0029 | 92.5 dB | std | 5 | yes | `dec16_p` → `dec7_2` → `dec5_1` → `dec3_0` → `dec2_59` |
| `3402x` | -0.0021 / +0.0030 | 92.5 dB | std | 8 | no | `dec7_2` → `dec3_2` ×3 → `dec3_1` → `dec3_0` → `dec2_59` |
| `3456x` | -0.0029 / +0.0011 | 92.6 dB | std | 6 | yes | `dec16_p` → `dec4_p3` → `dec3_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `3500x` | -0.0009 / +0.0008 | 91.5 dB | std | 7 | no | `dec7_2` → `dec5_2` ×2 → `dec5_1` → `dec2_1` → `dec2_59` |
| `3528x` | -0.0020 / +0.0030 | 92.5 dB | std | 6 | yes | `dec4_p` → `dec7_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `3584x` | -0.0024 / +0.0001 | 92.2 dB | std | 6 | yes | `dec16_p` → `dec4_p3` → `dec7_2` → `dec2_2` → `dec2_1` → `dec2_59` |
| `3600x` | -0.0021 / +0.0030 | 92.5 dB | std | 6 | yes | `dec8_p` → `dec5_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `3750x` | -0.0021 / +0.0029 | 92.5 dB | std | 7 | no | `dec5_2` ×3 → `dec5_1` → `dec3_0` → `dec2_59` |
| `3780x` | -0.0012 / +0.0008 | 92.3 dB | std | 8 | no | `dec7_2` → `dec5_2` → `dec3_2` ×2 → `dec3_1` → `dec2_1` → `dec2_59` |
| `3840x` | -0.0030 / +0.0005 | 92.3 dB | std | 6 | yes | `dec16_p` → `dec4_p3` → `dec5_2` → `dec3_1` → `dec2_1` → `dec2_59` |
| `3888x` | -0.0021 / +0.0030 | 92.5 dB | std | 7 | yes | `dec8_p` → `dec3_2` ×3 → `dec3_1` → `dec3_0` → `dec2_59` |
| `3920x` | -0.0008 / +0.0008 | 91.5 dB | std | 6 | yes | `dec4_p` → `dec7_2` ×2 → `dec5_1` → `dec2_1` → `dec2_59` |
| `4000x` | -0.0009 / +0.0008 | 91.5 dB | std | 6 | yes | `dec8_p` → `dec5_2` ×2 → `dec5_1` → `dec2_1` → `dec2_59` |
| `4032x` | -0.0021 / +0.0030 | 92.5 dB | std | 6 | yes | `dec16_p` → `dec2_3` → `dec7_2` → `dec3_1` → `dec3_0` → `dec2_59` |
| `4050x` | -0.0021 / +0.0030 | 92.5 dB | std | 8 | no | `dec5_2` ×2 → `dec3_2` ×2 → `dec3_1` → `dec3_0` → `dec2_59` |
| `4096x` | -0.0019 / +0.0001 | 92.2 dB | std | 8 | yes | `dec16_p` → `dec4_p3` → `dec2_2` ×4 → `dec2_1` → `dec2_59` |

Notes:

* `3x`, `5x`, `7x`, `15x`, `25x` and `125x` end with the long `/3`, `/5` or `/7` stage, which
  is limited to 48, 80 or 110 taps by the delay lines. They carry its passband ripple, the
  `/5` ones its 88.5 dB and `7x` its 85.8 dB. `3xF`, `5xF` and `7xF` are the flat-passband
  variants of `3x`, `5x` and `7x`, with less rejection.
* `27x` ends with a pair of `/3` stages designed together (`dec3_eqm` equalises `dec3_eql`),
  which brings the ripple down to +-0.06 dB.
* `9x` and `9xF` are pairs of the same kind. Their first stage runs at the input rate and
  has room for 30 taps only, so it equalises less: +-0.13 dB at 91.2 dB (`9x`), or
  +-0.03 dB at 80.0 dB (`9xF`). The stages of a pair are not valid in any other chain.

## Interpolators

Default clock ratio: the tile clock is the interpolation factor times the input rate
(`fdsp / fin` equals the rate change), so the output runs at the tile clock.

| Filter name | Passband (±0.4 f_in, dB) | Worst image (≥ 0.6 f_in) | Grade | Tiles | Same binary on 7-series and UltraScale | Chain |
|---|---|---|---|---|---|---|
| `i2x` | -0.0001 / +0.0001 | 95.3 dB | std | 8 | no | `int2_59` |
| `i4x` | -0.0003 / +0.0002 | 91.6 dB | std | 8 | no | `int2_59` → `int2_1` |
| `i6x` | -0.19 / +0.18 | 91.0 dB | rej | 8 | yes | `int2_59` → `int3_18r` |
| `i6xF` | -0.0035 / +0.0060 | 70.0 dB | flat | 8 | yes | `int2_39` → `int3_23l` |
| `i8x` | -0.0005 / +0.0002 | 91.3 dB | std | 6 | no | `int2_59` → `int2_1` → `int2_2` |
| `i12x` | -0.0009 / +0.0003 | 89.9 dB | std (exception) | 8 | no | `int2_59` → `int3_29` → `int2_2` |
| `i16x` | -0.0007 / +0.0002 | 91.4 dB | std | 5 | yes | `int2_59` → `int2_1` → `int2_2` ×2 |
| `i24x` | -0.0005 / +0.0001 | 91.5 dB | std | 7 | yes | `int2_59` → `int3_33` → `int2_2` ×2 |
| `i32x` | -0.0007 / +0.0002 | 93.3 dB | std | 6 | yes | `int2_59` → `int2_1` → `int2_2` ×3 |
| `i48x` | -0.0006 / +0.0001 | 91.5 dB | std | 7 | yes | `int2_59` → `int3_33` → `int2_2` ×3 |
| `i64x` | -0.0007 / +0.0002 | 93.3 dB | std | 7 | yes | `int2_59` → `int2_1` → `int2_2` ×4 |
| `i96x` | -0.0006 / +0.0001 | 91.5 dB | std | 8 | yes | `int2_59` → `int3_33` → `int2_2` ×4 |
| `i128x` | -0.0007 / +0.0002 | 93.3 dB | std | 8 | yes | `int2_59` → `int2_1` → `int2_2` ×5 |
| `i192x` | -0.0005 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int3_23` → `int2_2` ×4 |
| `i256x` | -0.0008 / +0.0002 | 90.8 dB | std | 8 | yes | `int2_59` → `int2_1` → `int2_2` ×5 → `int2_4` |
| `i384x` | -0.0005 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int3_23` → `int2_2` ×4 → `int2_4` |
| `i512x` | -0.0006 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int4_31` → `int2_2` ×3 → `int4_lin` |
| `i768x` | -0.0009 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int3_23` → `int2_2` ×3 → `int8_lin` |
| `i1024x` | -0.0006 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int4_31` → `int2_2` ×3 → `int8_lin` |
| `i1536x` | -0.0009 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int3_23` → `int2_2` ×3 → `int16_lin` |
| `i2048x` | -0.0006 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int4_31` → `int2_2` ×3 → `int16_lin` |
| `i3072x` | -0.0009 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int3_23` → `int2_2` ×3 → `int32_lin` |
| `i4096x` | -0.0006 / +0.0002 | 93.0 dB | std | 8 | yes | `int2_59` → `int2_1` → `int4_31` → `int2_2` ×3 → `int32_lin` |

Notes:

* x6 at the tile clock has 48 instructions per input sample, too few for a flat passband and
  full rejection together. `i6x` keeps the rejection: `int2_59` and the 18-tap `int3_18r`,
  a x3 without the third-band property, with +-0.19 dB of passband ripple. `i6xF` keeps the
  passband flat and has 70.0 dB.
* There is no `i3x`: a standalone x3 needs `fdsp / fin = 6`, twice the tile clock the other
  interpolators run at.
