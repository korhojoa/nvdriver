// SPDX-License-Identifier: GPL-2.0
static struct nv_rs_usb_dock *dock_of(struct pci_dev *pdev)
{
    if (!pdev || !pdev->bus || pdev->bus->ops != &nv_rs_usb_dock_pci_ops) return NULL;
    return pdev->bus->sysdata;
}

/* A partial IN or an ambiguous doorbell leaves endpoint ownership
 * unknown. Block further transactions until a fresh bind. */
static void dock_stop_io(struct nv_rs_usb_dock *d, int rc)
{
    unsigned long flags;
    spin_lock_irqsave(&d->cfg_lock, flags);
    nv_rs_usb_config_fail(&d->config, rc);
    spin_unlock_irqrestore(&d->cfg_lock, flags);
}

/* Called with io held. The spinlock covers only the cache and queue. */
static int dock_flush_locked(struct nv_rs_usb_dock *d)
{
    struct nv_rs_usb_write w[DOCK_PENDING];
    unsigned long flags;
    int n, i, rc;

    if (d->gone)
        return -ENODEV;
    spin_lock_irqsave(&d->cfg_lock, flags);
    n = nv_rs_usb_config_drain(&d->config, w);
    spin_unlock_irqrestore(&d->cfg_lock, flags);
    if (n < 0)
        return n;
    for (i = 0; i < n; i++) {
        rc = dock_cfg_wr(d, d->gpu_bus, w[i].where, w[i].size, w[i].val);
        if (!rc)
            continue;
        spin_lock_irqsave(&d->cfg_lock, flags);
        nv_rs_usb_config_fail(&d->config, rc);
        spin_unlock_irqrestore(&d->cfg_lock, flags);
        dev_err(&d->intf->dev, "config write 0x%03x failed (%d), rebind required\n", w[i].where, rc);
        return rc;
    }
    return 0;
}

static int dock_pci_read(struct pci_bus *bus, unsigned int devfn, int where, int size, u32 *val)
{
    struct nv_rs_usb_dock *d = bus->sysdata;
    unsigned long flags;
    int rc;

    spin_lock_irqsave(&d->cfg_lock, flags);
    rc = nv_rs_usb_config_read(&d->config, devfn, where, size, val);
    spin_unlock_irqrestore(&d->cfg_lock, flags);
    return rc;
}

static int dock_pci_write(struct pci_bus *bus, unsigned int devfn, int where, int size, u32 val)
{
    struct nv_rs_usb_dock *d = bus->sysdata;
    unsigned long flags;
    int rc;

    spin_lock_irqsave(&d->cfg_lock, flags);
    rc = nv_rs_usb_config_write(&d->config, devfn, where, size, val);
    if (!rc && d->config.npending)
        schedule_work(&d->flush_work);
    spin_unlock_irqrestore(&d->cfg_lock, flags);
    return rc;
}

/* An SRAM read the GPU starts itself: begin arms the bulk IN of SRAM [0, ALIGN(off + n, 512)); the caller
 * then has the GPU fill [off, off + n) and write the completion queue (bus 0x82200c, the MSI address
 * nv_rs_usb_dock_msi_arm sets), and finish receives it (`go` false: the GPU part failed, nothing comes).
 * Between the two, other dock traffic may run; another SRAM read may not. */
int nv_rs_usb_dock_sram_read_begin(struct pci_dev *pdev, u32 off, size_t n)
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    int rc;
    if (!d) return -ENODEV;
    mutex_lock(&d->sram_rd);
    mutex_lock(&d->io);
    rc = nv_rs_usb_sram_start(&d->port, d, &d->armed_read, off, NULL, n, dock_flush_locked, dock_sram_arm);
    mutex_unlock(&d->io);
    if (rc) mutex_unlock(&d->sram_rd);
    return rc;
}

int nv_rs_usb_dock_sram_read_finish(struct pci_dev *pdev, u32 off, void *dst, size_t n, bool go)
{
    struct nv_rs_usb_dock *d = dock_of(pdev);
    unsigned long flags;
    int rc, error;
    if (!d) return -ENODEV;
    mutex_lock(&d->io);
    spin_lock_irqsave(&d->cfg_lock, flags);
    error = d->config.cfg_error;
    spin_unlock_irqrestore(&d->cfg_lock, flags);
    rc = nv_rs_usb_sram_finish(&d->armed_read, &d->port, off, dst, n, go, d->gone, error,
                                 usb_dock_async_download ? dock_receive : NULL);
    mutex_unlock(&d->io);
    mutex_unlock(&d->sram_rd);
    if (go && rc) dev_warn_ratelimited(&pdev->dev, "usb dock: GPU-started SRAM read of %zu bytes at %#x failed (%d)\n", n, off, rc);
    return rc;
}

/* Stop accepting config work before cancellation. A failed PCI scan
 * can already have issued config writes via the virtual bus callbacks. */
static void dock_quiesce(struct nv_rs_usb_dock *d)
{
    unsigned long flags;

    mutex_lock(&d->io);
    spin_lock_irqsave(&d->cfg_lock, flags);
    d->gone = true;
    nv_rs_usb_config_fail(&d->config, -ENODEV);
    spin_unlock_irqrestore(&d->cfg_lock, flags);
    mutex_unlock(&d->io);
    /* A split SRAM read drops io after arming but holds sram_rd until
     * finish. Wait outside io so finish can observe gone and release it. */
    mutex_lock(&d->sram_rd);
    mutex_unlock(&d->sram_rd);
    cancel_work_sync(&d->flush_work);
}
