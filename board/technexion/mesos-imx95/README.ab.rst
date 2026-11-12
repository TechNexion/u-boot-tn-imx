.. SPDX-License-Identifier: GPL-2.0+

MESOS i.MX95 SWUpdate A/B boot
============================

Build with mesos-imx95_defconfig. The default boot command now targets the
GPT A/B layout: boot A/root A are p1/p3, boot B/root B are p2/p4, and p5 is
shared Linux data. The single/recovery raw-offset layout is not supported
by this default boot command.

The boot device is still selected by the board's MMC autodetection.
``ab_select`` obtains the selected root partition's UUID and passes
``root=PARTUUID=...`` to Linux. Neither bootflow scanning nor boot.scr is
used by the A/B path. Existing kernel/FIT/AHAB loading helpers are retained;
secure-boot deployments must update the signed container used by that path,
not just Image and the DTB.

SWUpdate contract
-----------------

Only update the inactive slot. After all payloads have succeeded, set:

* ``bootslot`` to ``a`` or ``b`` (the newly installed slot).
* ``upgrade_available=1``, ``bootcount=0``, and ``ustate=1``.

The BOOTCOUNT_ENV backend persists the attempt count while a trial is
pending. With bootlimit=3, the fourth boot invokes altbootcmd. A load or
boot-command failure that returns to U-Boot triggers immediate rollback.
Rollback switches to the other slot, clears upgrade_available/bootcount,
sets SWUpdate's failed state (ustate=3), saves the environment, and attempts
that slot once. This relies on the inactive-slot update rule: the other
slot must be the previously working system. A stable-slot failure does not
blindly switch to a possibly incomplete inactive slot. Invalid slot names,
missing UUIDs and failed rollback saves stop at the U-Boot console.

A hung kernel/application requires a watchdog or external reset; bootcount
alone cannot reset the board. This change does not enable a watchdog or add
redundant environment storage.

Linux integration
-----------------

Both root filesystems must mount shared data and confirm a trial only after
application health checks pass. The current Yocto 09-swupdate-args hook
clears upgrade_available/bootcount when the updater starts; disable that
behaviour for swu-double before testing application-level rollback.

After health checks pass, clear upgrade_available and bootcount together
using the board's fw_setenv implementation, for example::

    printf 'upgrade_available 0\nbootcount 0\n' > /run/ab-confirm.env
    fw_setenv -s /run/ab-confirm.env

Integrate SWUpdate/suricatta's ustate reporting with that same health check.
Do not report a successful update merely because the updater service starts.
Verify fw_env.config points at the same MMC device and hardware partition
as U-Boot: the configured offset is 0x700000 and size is 0x4000. Do not assume
that a Linux mmcblk number equals the U-Boot MMC number.

Migrating a saved environment
----------------------------

Reflashing U-Boot does not replace a saved environment. On a device with the
new A/B disk layout and a known-good A slot, interrupt the new U-Boot and
reset only the relevant variables (preserving MAC addresses and board data)::

    env default bootcmd altbootcmd ab_select ab_boot_slot ab_rollback ab_bootcmd
    env default bootslot bootlimit bootcount upgrade_available
    env default mmcargs mmcboot loadimage loadfdt loadcntr boot_os auth_os
    saveenv

Check ``printenv bootcmd bootslot bootlimit mmcdev`` and ``part list mmc
${mmcdev}`` before booting. To start from a known-good B slot instead, set
``bootslot b`` before saveenv. Clear/report any old SWUpdate transaction
state as part of the Linux migration. The old single/recovery disk image
cannot be used with these defaults.

Validation
----------

Build U-Boot and SPL with the MESOS defconfig, then package them using the
board's matching ATF/SM/OEI/DDR firmware. A standalone U-Boot build is not a
complete flashable i.MX95 boot image. On hardware, validate both slot boots,
trial confirmation, reset-driven bootlimit rollback, a missing kernel/DTB,
and power-loss recovery. A full disk-image reflash overwrites shared data.
