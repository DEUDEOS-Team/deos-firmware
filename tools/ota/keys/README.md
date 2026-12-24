# DEOS MCUboot ECDSA-P256 Signing Keys

- **`deos_dev_ec256.pem`**: Development/bench signing key used by `apps/*/sysbuild.conf`.
- **Production warning**: Before deploying on the competition/production vehicle, generate a dedicated private key stored outside Git (CI secret or encrypted vault) and point `SB_CONFIG_BOOT_SIGNATURE_KEY_FILE` at it:
  ```bash
  imgtool keygen -k deos_prod_ec256.pem -t ecdsa-p256
  ```
- Any image signed with a different key is rejected by MCUboot at reset time.
