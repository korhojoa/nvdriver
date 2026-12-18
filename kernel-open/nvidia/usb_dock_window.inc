// SPDX-License-Identifier: MIT
/* The kernel pool uses BAR1 offsets, while mirror transfers use
 * offsets relative to this window. Read the base and length together. */
int nv_rs_pci_usb_wc_window(struct nv_rs_pci *p, u64 *base, u64 *bytes)
{
    int rc = 0;

    if (!p || !p->usb || !base || !bytes)
        return -EINVAL;
    mutex_lock(&p->access);
    if (nv_rs_pci_is_removed(p))
        rc = -ENODEV;
    else {
        *base = p->usb_wc_off;
        *bytes = p->usb_wc ? p->bar1_wc_length : 0;
    }
    mutex_unlock(&p->access);
    return rc;
}
