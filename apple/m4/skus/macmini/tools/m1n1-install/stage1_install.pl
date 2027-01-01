#!/usr/bin/perl
# Direct m1n1 stage1 staging for Mac mini M4 (Mac16,10 / j773g).
# Creates the APFS startup stub, 512 MiB ESP, restore bundle, Recovery image and
# m1n1 boot objects on the internal NVMe. Stops before `bless` (Volume Owner
# password + local terminal) and before 1TR finalization.
#
# Usage (as root):
#   perl stage1_install.pl --check --assets <assets_dir>
#   perl stage1_install.pl --apply --assets <assets_dir>
use strict;
use warnings;
use JSON::PP qw(decode_json encode_json);
use File::Temp qw(tempfile);
use IPC::Open3;
use Symbol qw(gensym);
use File::Path qw(make_path);
use File::Basename qw(dirname);
use Fcntl qw(:DEFAULT :flock);

my $STUB_BYTES   = 2499805184;   # alignDown(2_500_000_000, 1MiB)
my $EFI_BYTES    = 536870912;
my $SHRINK_EXTRA = 16 * 1024 * 1024;
my $VOLUME_NAME  = 'EwokOS';
my $EFI_LABEL     = 'EWOKOS_EFI';   # distinct from stub System volume 'EwokOS'
my $OWNER        = $ENV{SUDO_USER} || $ENV{USER} || getpwuid($<) || 'root';
my ($pw_name, $pw_passwd, $pw_uid, $pw_gid, $pw_quota, $pw_comment, $pw_gecos, $pw_dir) = getpwnam($OWNER);
my $USER_HOME    = $pw_dir || $ENV{HOME} || '/tmp';
$USER_HOME =~ s{/$}{};
my $WORK_DIR     = "$USER_HOME/ewokos-m1n1-install";

sub run3 {
    my (@cmd) = @_;
    my $err = gensym;
    my ($in, $out);
    my $pid = eval { open3($in, $out, $err, @cmd) };
    if ($@) { return (-1, '', "exec failed: $@"); }
    close $in;
    local $/;
    my $so = <$out> // '';
    my $se = <$err> // '';
    waitpid($pid, 0);
    my $rc = $? >> 8;
    return ($rc, $so, $se);
}

sub run_ok {
    my (@cmd) = @_;
    my ($rc, $so, $se) = run3(@cmd);
    if ($rc != 0) {
        die sprintf("command failed (%d): %s\n%s%s\n", $rc, join(' ', @cmd), $so, $se);
    }
    return ($so, $se);
}

sub slurp {
    my ($path) = @_;
    open(my $fh, '<', $path) or die "open $path: $!";
    binmode($fh);
    local $/;
    my $d = <$fh>;
    close $fh;
    return defined($d) ? $d : '';
}

sub spew_text {
    my ($path, $data, $mode) = @_;
    make_path(dirname($path)) unless -d dirname($path);
    open(my $fh, '>', $path) or die "write $path: $!";
    print $fh $data;
    close $fh;
    chmod($mode, $path) if defined $mode;
}

sub slurp_text { my ($p) = @_; return slurp($p); }

sub json_from_plist_text {
    my ($xml) = @_;
    my ($fh, $tmp) = tempfile('m1n1-plist-XXXXXX', SUFFIX => '.plist');
    binmode($fh);
    print $fh $xml;
    close $fh;
    my ($rc, $out, $err) = run3('/usr/bin/plutil', '-convert', 'json', '-o', '-', $tmp);
    unlink($tmp);
    die "plutil json failed: $err\n" if $rc != 0;
    return decode_json($out);
}

sub diskutil_json {
    my (@args) = @_;
    my ($rc, $out, $err) = run3('/usr/sbin/diskutil', @args, '-plist');
    die "diskutil @args failed: $out $err\n" if $rc != 0;
    return json_from_plist_text($out);
}

sub device_info {
    my ($dev) = @_;
    my ($rc, $out, $err) = run3('/usr/sbin/diskutil', 'info', '-plist', $dev);
    die "diskutil info $dev failed: $out $err\n" if $rc != 0;
    return json_from_plist_text($out);
}

sub disk_partitions {
    my ($disk) = @_;
    my ($lrc, $lout, $lerr) = run3('/usr/sbin/diskutil', 'list', '-plist', $disk);
    die "diskutil list $disk failed: $lout $lerr\n" if $lrc != 0;
    my $d = json_from_plist_text($lout);
    my $disks = $d->{AllDisksAndPartitions} || [];
    my ($me) = grep { ($_->{DeviceIdentifier} // '') eq $disk } @$disks;
    die "disk $disk not found in diskutil list\n" unless $me;
    my @parts;
    for my $p (@{$me->{Partitions} || []}) {
        my $info = device_info($p->{DeviceIdentifier});
        push @parts, {
            id => $info->{DeviceIdentifier},
            content => $info->{Content} // '',
            uuid => $info->{DiskUUID} // '',
            offset => 0 + ($info->{PartitionMapPartitionOffset} // 0),
            size => 0 + ($info->{Size} // 0),
            mount => $info->{MountPoint} // '',
        };
    }
    @parts = sort { $a->{offset} <=> $b->{offset} } @parts;
    return @parts;
}

sub apfs_list { return diskutil_json('apfs', 'list'); }

sub container_for_store {
    my ($store) = @_;
    my $a = apfs_list();
    for my $c (@{$a->{Containers} || []}) {
        return $c if ($c->{DesignatedPhysicalStore} // '') eq $store;
    }
    return undef;
}

sub volume_by_role {
    my ($container, $role) = @_;
    for my $v (@{$container->{Volumes} || []}) {
        my $roles = $v->{Roles} || [];
        return $v if grep { $_ eq $role } @$roles;
    }
    return undef;
}

sub role_of {
    my ($v) = @_;
    return join(',', @{$v->{Roles} || []});
}

sub version_ge {
    my ($v, $min) = @_;
    my @a = split(/[^0-9]+/, $v // '');
    my @b = split(/[^0-9]+/, $min // '');
    my $n = @a > @b ? scalar(@a) : scalar(@b);
    for my $i (0 .. $n - 1) {
        my $x = $a[$i] // 0;
        my $y = $b[$i] // 0;
        return 1 if $x > $y;
        return 0 if $x < $y;
    }
    return 1;
}

sub sha256_file {
    my ($path) = @_;
    my ($rc, $out, $err) = run3('/usr/bin/shasum', '-a', '256', $path);
    die "shasum failed for $path: $err\n" if $rc != 0;
    my ($h) = $out =~ /^([0-9a-fA-F]{64})/;
    die "cannot parse shasum output for $path\n" unless $h;
    return lc($h);
}

sub recovery_dmg_name {
    my ($assets) = @_;
    my $man = decode_json(slurp_text("$assets/manifest.json"));
    return "Recovery-" . ($man->{restore_version} // '26.6.2') . ".dmg";
}

sub mount_point {
    my ($dev) = @_;
    my $info = device_info($dev);
    if (!($info->{MountPoint} // '')) {
        my ($rc, $out, $err) = run3('/usr/sbin/diskutil', 'mount', $dev);
        # already mounted or mount failure: re-read info
        $info = device_info($dev);
    }
    my $mp = $info->{MountPoint} // '';
    die "no mount point for $dev\n" unless $mp;
    return $mp;
}

sub add_partition_after {
    my ($after, $type, $label, $size, $expect_content) = @_;
    my @before = map { $_->{id} } disk_partitions('disk0');
    my %seen = map { $_ => 1 } @before;
    my ($rc, $out, $err) = run3('/usr/sbin/diskutil', 'addPartition', $after, $type, $label, $size);
    if ($rc != 0) {
        die "diskutil addPartition $type $label $size failed: $out $err\n";
    }
    my @after = disk_partitions('disk0');
    my @new = grep { !$seen{$_->{id}} && ($_->{content} // '') eq $expect_content } @after;
    die "cannot identify new $expect_content partition (got " . join(',', map { $_->{id}.':'.$_->{content} } @after) . ")\n" unless @new == 1;
    return $new[0];
}

sub check_preconditions {
    my ($assets, $apply) = @_;
    die "must run as root\n" unless $> == 0;
    die "assets directory missing: $assets\n" unless -d $assets;
    my $model = `sysctl -n hw.model 2>/dev/null`;
    chomp $model;
    die "wrong model: $model (expected Mac16,10)\n" unless $model eq 'Mac16,10';
    my $tt = `ioreg -l -p IODeviceTree -n chosen 2>/dev/null | grep -o '\"target-type\" = <\"[^\"]*\"' | head -1`;
    if ($tt =~ /\"([^\"]+)\"\s*$/) {
        die "wrong target-type: $1 (expected J773g)\n" unless $1 eq 'J773g';
    }
    # running macOS version (CoreServices SystemVersion.plist like Gravity)
    my $sv = json_from_plist_text(slurp_text('/System/Library/CoreServices/SystemVersion.plist'));
    my $macos = $sv->{ProductVersion} // '';
    die "macOS $macos is below 26.5; upgrade macOS before stage1\n" unless version_ge($macos, '26.5');
    # system firmware SFR
    my $sfr = json_from_plist_text(slurp_text('/System/Volumes/iSCPreboot/SFR/current/SystemVersion.plist'));
    my $fw = $sfr->{ProductVersion} // '';
    die "system firmware $fw is below 27.2.1\n" unless version_ge($fw, '27.2.1');
    my ($frc, $fout) = run3('/usr/bin/fdesetup', 'status');
    die "FileVault is not off: $fout\n" if $fout !~ /FileVault is Off/;
    my ($trc, $tout) = run3('/usr/bin/tmutil', 'listlocalsnapshots', '/');
    if ($trc == 0 && $tout =~ /com\.apple\.TimeMachine\./) {
        die "Time Machine local snapshots exist; delete them before resizing\n";
    }
    # stock 3-partition layout, internal disk0, 4Kn
    my $d0 = device_info('disk0');
    die "disk0 is not internal whole disk\n" unless ($d0->{Internal} // 0) && ($d0->{WholeDisk} // 0);
    die "disk0 block size is not 4096\n" unless (0 + ($d0->{DeviceBlockSize} // 0)) == 4096;
    my @parts = disk_partitions('disk0');
    my @expect = ('Apple_APFS_ISC', 'Apple_APFS', 'Apple_APFS_Recovery');
    # resume layout: stub/ESP already removed but EwokOS ext3 rootfs kept
    my @expect_linux = ('Apple_APFS_ISC', 'Apple_APFS', 'Linux Filesystem', 'Apple_APFS_Recovery');
    my @actual = map { $_->{content} } @parts;
    die "unexpected partition layout: @actual\n"
        unless join(',', @actual) eq join(',', @expect)
            || join(',', @actual) eq join(',', @expect_linux);
    for my $i (0..$#parts) {
        die "partition $i is mounted unexpectedly\n" if $parts[$i]->{mount};
    }
    if (@parts == 4) {
        my $gap = $parts[3]->{offset} - ($parts[2]->{offset} + $parts[2]->{size});
        die "gap after Linux partition too small: $gap (need " . ($STUB_BYTES + $EFI_BYTES) . ")\n"
            if $gap < ($STUB_BYTES + $EFI_BYTES);
    } else {
        my $apfs2 = $parts[1]->{size};
        # limits text
        my ($lrc, $lout, $lerr) = run3('/usr/sbin/diskutil', 'apfs', 'resizeContainer', $parts[1]->{id}, 'limits');
        die "cannot read resize limits: $lout $lerr\n" if $lrc != 0;
        my ($minb) = $lout =~ /Minimum .*?:\s+\S+ GB \((\d+) Bytes\)/;
        $minb ||= 0;
        my $extra = 64 * 1024 * 1024; # keep some headroom over minimum
        die "APFS container cannot shrink enough (min=$minb size=$apfs2)\n"
            if ($apfs2 - ($STUB_BYTES + $EFI_BYTES + $SHRINK_EXTRA)) < ($minb + $extra);
    }
    # assets manifest and required files
    my $man = decode_json(slurp_text("$assets/manifest.json"));
    die "asset board mismatch\n" unless ($man->{board} // '') eq 'j773g';
    my $rec_name = recovery_dmg_name($assets);
    for my $f ('base/m1n1-stage1.bin', 'base/m1n1-boot.bin', "base/$rec_name",
               'base/m1n1_helper', 'base/finish_1tr.sh', 'base/stage1_bless.sh',
               'restore/BuildManifest.plist', 'restore/kernelcache.release.mac16g',
               'restore/Bootability/Bootability.trustcache',
               'system/PlatformSupport.plist', 'system/SystemVersion.plist',
               'system/.IAPhysicalMedia', 'system/.VolumeIcon.icns',
               'system/usr/standalone/bootcaches.plist') {
        die "asset missing: $f\n" unless -f "$assets/$f";
    }
    die "asset checksum mismatch: m1n1-stage1.bin\n"
        unless sha256_file("$assets/base/m1n1-stage1.bin") eq ($man->{stage1_sha256} // '');
    die "asset checksum mismatch: m1n1-boot.bin\n"
        unless sha256_file("$assets/base/m1n1-boot.bin") eq ($man->{stage2_sha256} // '');
    die "asset checksum mismatch: $rec_name\n"
        unless sha256_file("$assets/base/$rec_name") eq ($man->{recovery_dmg_sha256} // '');
    if ($apply) {
        die "work directory already exists: $WORK_DIR (refusing automatic retry)\n" if -e $WORK_DIR;
    }
    return ($model, $macos, $fw, \@parts);
}

sub run_apply {
    my ($assets) = @_;
    my ($model, $macos, $fw, $parts) = check_preconditions($assets, 1);
    printf "Preconditions OK: model=%s macOS=%s firmware=%s\n", $model, $macos, $fw;

    make_path("$WORK_DIR/backup");
    my @backup_cmds = (
        ['info', '-plist', 'disk0'],
        ['list', '-plist', 'disk0'],
        ['apfs', 'list', '-plist'],
    );
    my $idx = 0;
    for my $cmd (@backup_cmds) {
        my ($rc, $out, $err) = run3('/usr/sbin/diskutil', @$cmd);
        die "backup failed: $err\n" if $rc != 0;
        spew_text(sprintf("%s/backup/%02d.plist", $WORK_DIR, $idx++), $out);
    }
    spew_text("$WORK_DIR/backup/layout-before.json", encode_json(\@$parts));
    my $lock = "$WORK_DIR/lock";
    sysopen(my $lfh, $lock, O_WRONLY | O_CREAT | O_EXCL) or die "cannot create lock $lock: $!\n";
    print $lfh "started\n";
    close $lfh;

    # locate macOS APFS partition by layout content/order, never by a saved
    # disk0sN string (device numbering can change after reboots/resets).
    my $macos_part = $parts->[1];
    die "macOS APFS partition not at expected offset order\n"
        unless $macos_part && $macos_part->{content} eq 'Apple_APFS';
    my $macos_dev = $macos_part->{id};
    my $anchor_dev = $macos_dev;
    if (@$parts == 4 && $parts->[2]->{content} eq 'Linux Filesystem') {
        # resume layout: stub/ESP were removed; reuse the existing gap after
        # the EwokOS rootfs instead of shrinking macOS again
        $anchor_dev = $parts->[2]->{id};
        print "Keeping macOS container size; reusing free gap after $anchor_dev ...\n";
    } else {
        my $new_size = $macos_part->{size} - ($STUB_BYTES + $EFI_BYTES + $SHRINK_EXTRA);
        $new_size = int($new_size / 1048576) * 1048576;
        die "refusing: new APFS size $new_size too small\n" if $new_size < 20 * 1024 * 1024 * 1024;

        print "Resizing $macos_dev to $new_size bytes ...\n";
        run_ok('/usr/sbin/diskutil', 'apfs', 'resizeContainer', $macos_dev, $new_size);
    }

    my @now = disk_partitions('disk0');
    my ($p2) = grep { $_->{id} eq $anchor_dev } @now;
    my ($p3) = grep { $_->{content} eq 'Apple_APFS_Recovery' } @now;
    die "Recovery partition not found after resize\n" unless $p3;
    my $gap = $p3->{offset} - ($p2->{offset} + $p2->{size});
    die "freed gap $gap too small (need " . ($STUB_BYTES + $EFI_BYTES) . ")\n"
        if $gap < ($STUB_BYTES + $EFI_BYTES);

    print "Creating APFS stub partition ...\n";
    my $stub = add_partition_after($anchor_dev, 'apfs', $VOLUME_NAME, $STUB_BYTES, 'Apple_APFS');
    my $stub_dev = $stub->{id};
    printf "Stub partition: %s offset=%d size=%d\n", $stub_dev, $stub->{offset}, $stub->{size};

    # Prepare APFS volumes: Data, System(grouped), Preboot, Recovery
    my $container = container_for_store($stub_dev);
    die "new stub APFS container not found\n" unless $container;
    my $ref = $container->{ContainerReference};
    my $data = volume_by_role($container, 'Data');
    if (!$data) {
        my ($empty) = grep { role_of($_) eq '' } @{$container->{Volumes} || []};
        if ($empty) {
            run_ok('/usr/sbin/diskutil', 'apfs', 'changeVolumeRole', $empty->{DeviceIdentifier}, 'D');
            run_ok('/usr/sbin/diskutil', 'rename', $empty->{DeviceIdentifier}, "$VOLUME_NAME - Data");
        } else {
            run_ok('/usr/sbin/diskutil', 'apfs', 'addVolume', $ref, 'apfs', "$VOLUME_NAME - Data", '-role', 'D');
        }
        $container = container_for_store($stub_dev);
        $data = volume_by_role($container, 'Data');
    }
    die "Data volume missing\n" unless $data;
    if (!volume_by_role($container, 'System')) {
        run_ok('/usr/sbin/diskutil', 'apfs', 'addVolume', $ref, 'apfs', $VOLUME_NAME,
               '-role', 'S', '-groupWith', $data->{DeviceIdentifier});
    }
    for my $r (['Preboot', 'B'], ['Recovery', 'R']) {
        if (!volume_by_role($container, $r->[0])) {
            run_ok('/usr/sbin/diskutil', 'apfs', 'addVolume', $ref, 'apfs', $r->[0], '-role', $r->[1]);
        }
    }
    $container = container_for_store($stub_dev);
    my $sys = volume_by_role($container, 'System');
    my $data_now = volume_by_role($container, 'Data');
    my $preboot = volume_by_role($container, 'Preboot');
    my $recovery = volume_by_role($container, 'Recovery');
    die "stub volumes incomplete\n" unless $sys && $data_now && $preboot && $recovery;
    printf "Stub volumes: System=%s Data=%s Preboot=%s Recovery=%s\n",
        $sys->{DeviceIdentifier}, $data_now->{DeviceIdentifier},
        $preboot->{DeviceIdentifier}, $recovery->{DeviceIdentifier};

    # Create + format ESP
    print "Creating 512 MiB EFI partition ...\n";
    my $efi = add_partition_after($stub_dev, '%EFI%', '%noformat%', $EFI_BYTES, 'EFI');
    my $efi_dev = $efi->{id};
    my $efi_uuid = lc($efi->{uuid});
    die "ESP GPT UUID missing\n" unless $efi_uuid =~ /^[0-9a-f-]{36}$/;
    run3('/usr/sbin/diskutil', 'unmount', 'force', $efi_dev);
    run_ok('/sbin/newfs_msdos', '-F', '32', '-v', $EFI_LABEL, '-I', '0x97000001', "/dev/r$efi_dev");
    printf "EFI partition: %s uuid=%s\n", $efi_dev, $efi_uuid;

    # Mount stub volumes
    my $sys_mnt = mount_point($sys->{DeviceIdentifier});
    my $data_mnt = mount_point($data_now->{DeviceIdentifier});
    my $pre_mnt = mount_point($preboot->{DeviceIdentifier});
    my $rec_mnt = mount_point($recovery->{DeviceIdentifier});
    my $sys_info = device_info($sys->{DeviceIdentifier});
    my $vgid = $sys_info->{APFSVolumeGroupID} // '';
    if (!$vgid) {
        my $vg = diskutil_json('apfs', 'listVolumeGroups', $ref);
        for my $c (@{$vg->{Containers} || []}) {
            for my $g (@{$c->{VolumeGroups} || []}) {
                for my $v (@{$g->{Volumes} || []}) {
                    if (($v->{DeviceIdentifier} // '') eq $sys->{DeviceIdentifier}) {
                        $vgid = $g->{APFSVolumeGroupUUID} // '';
                    }
                }
            }
        }
    }
    die "cannot determine stub VGID\n" unless $vgid =~ /^[0-9A-Fa-f-]{36}$/;
    my $sys_uuid = $sys->{APFSVolumeUUID};
    my $pre_uuid = $preboot->{APFSVolumeUUID};
    printf "VGID=%s SYSTEM_UUID=%s PREBOOT_UUID=%s\n", $vgid, $sys_uuid, $pre_uuid;

    # ISC UUID (iSCPreboot volume)
    my $isc_uuid = '';
    my $al = apfs_list();
    for my $c (@{$al->{Containers} || []}) {
        for my $v (@{$c->{Volumes} || []}) {
            my $name = $v->{Name} // '';
            my $roles = join(',', @{$v->{Roles} || []});
            if ($name =~ /iSCPreboot/i || ($roles eq 'Preboot' && $name ne 'Preboot')) {
                $isc_uuid = $v->{APFSVolumeUUID} // '' if $name =~ /iSCPreboot/i;
            }
        }
    }

    # ---- Preboot restore bundle ----
    my $restore_dir = "$pre_mnt/$vgid/restore";
    make_path($restore_dir);
    run_ok('/bin/cp', '-R', "$assets/restore/.", "$restore_dir/");
    print "Preboot restore bundle staged at $restore_dir\n";

    # ---- System volume ----
    my $app = "$sys_mnt/Finish Installation.app";
    make_path("$sys_mnt/System/Library/CoreServices", "$sys_mnt/usr/standalone",
              "$app/Contents/MacOS", "$app/Contents/Resources/en.lproj");
    run_ok('/bin/cp', "$assets/system/PlatformSupport.plist", "$sys_mnt/System/Library/CoreServices/PlatformSupport.plist");
    run_ok('/bin/cp', "$assets/system/SystemVersion.plist", "$sys_mnt/System/Library/CoreServices/SystemVersion.plist");
    run_ok('/bin/cp', "$assets/system/usr/standalone/bootcaches.plist", "$sys_mnt/usr/standalone/bootcaches.plist");
    run_ok('/bin/cp', "$assets/system/.IAPhysicalMedia", "$sys_mnt/.IAPhysicalMedia");
    run_ok('/bin/cp', "$assets/system/.VolumeIcon.icns", "$sys_mnt/.VolumeIcon.icns");

    # Build m1n1 boot object (stage1 + Graviton variables, 64K aligned)
    my $boot_vars = "chosen.gravity,efi-system-partition=$efi_uuid\n"
                  . "chainload=$efi_uuid;m1n1/boot.bin\n";
    my $stage1 = slurp("$assets/base/m1n1-stage1.bin");
    my $boot_blob = $stage1 . $boot_vars . "\0\0\0\0";
    my $rem = length($boot_blob) % 65536;
    $boot_blob .= "\0" x (65536 - $rem) if $rem;
    spew_text("$app/Contents/Resources/boot.bin", $boot_blob, 0644);
    my $boot_sha = sha256_file("$app/Contents/Resources/boot.bin");
    print "Built boot.bin (${\ length($boot_blob) } bytes) sha256=$boot_sha\n";

    my $info_plist = <<'PLIST';
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleDisplayName</key><string>Finish Installation</string>
    <key>CFBundleExecutable</key><string>finish-launcher</string>
    <key>CFBundleIdentifier</key><string>org.ewokos.finish-installation</string>
    <key>CFBundleName</key><string>Finish Installation</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>1.0</string>
    <key>CFBundleVersion</key><string>1</string>
</dict>
</plist>
PLIST
    spew_text("$app/Contents/Info.plist", $info_plist, 0644);
    spew_text("$app/Contents/Resources/en.lproj/InfoPlist.strings",
              "\"CFBundleDisplayName\" = \"Finish Installation\";\n", 0644);
    my $launcher = <<"SH";
#!/bin/sh
# Mount the EwokOS ESP dynamically and run finish_1tr.sh --apply --yes through
# a wrapper script: Terminal does not forward extra argv to the target script,
# so the wrapper carries the flags and auto-reboots on success.
set -u
/usr/sbin/diskutil mount "/dev/$efi_dev" >/dev/null 2>&1 || true
for d in \$(/usr/sbin/diskutil list 2>/dev/null | /usr/bin/awk '/EFI/{print \$NF}'); do
    /usr/sbin/diskutil mount "\$d" >/dev/null 2>&1 || true
done
MNT=""
for p in /Volumes/*; do
    if [ -f "\$p/EFI/EWOKOS/finish_1tr.sh" ]; then MNT="\$p"; break; fi
done
[ -n "\$MNT" ] || exit 1
WRAP=/tmp/ewokos-finish-auto.sh
/bin/cat > "\$WRAP" <<WRAP
#!/bin/sh
if "\$MNT/EFI/EWOKOS/finish_1tr.sh" --apply --yes; then
    echo "FINISH_OK: rebooting into EwokOS in 5 seconds..."
    /bin/sleep 5
    /sbin/reboot
else
    echo "Finalization STOPPED. Press enter to reboot back to macOS."
    read _
    /sbin/reboot
fi
WRAP
/bin/chmod 755 "\$WRAP"
TERM_APP="/System/Applications/Utilities/Terminal.app/Contents/MacOS/Terminal"
exec "\$TERM_APP" "\$WRAP"
SH
    spew_text("$app/Contents/MacOS/finish-launcher", $launcher, 0755);

    # Data volume + admin recovery info
    make_path("$data_mnt/private/var/db/dslocal");
    my $root_info = device_info('/');
    my $mac_vgid = $root_info->{APFSVolumeGroupID} // '';
    my $admin_src = "/System/Volumes/Preboot/$mac_vgid/var/db/AdminUserRecoveryInfo.plist";
    die "missing macOS AdminUserRecoveryInfo: $admin_src\n" unless -f $admin_src;
    make_path("$pre_mnt/$vgid/var/db");
    my $admin_dst = "$pre_mnt/$vgid/var/db/AdminUserRecoveryInfo.plist";
    run3('/usr/bin/chflags', 'noschg', $admin_dst);
    run_ok('/bin/cp', $admin_src, $admin_dst);
    run3('/usr/bin/chflags', 'schg', $admin_dst);

    # restore symlink in System volume
    my $restore_path = 'restore';
    my $bc = json_from_plist_text(slurp_text("$assets/restore/usr/standalone/bootcaches.plist"));
    if (($bc->{bless2}{RestoreBundlePath} // '') =~ /\S/) {
        $restore_path = $bc->{bless2}{RestoreBundlePath};
    }
    my $restore_link = "$sys_mnt/$restore_path";
    unlink($restore_link);
    symlink($restore_dir, $restore_link) or die "symlink $restore_link: $!\n";

    # Recovery compressed BaseSystem
    my $recovery_dst = "$rec_mnt/$vgid/usr/standalone/firmware/arm64eBaseSystem.dmg";
    make_path(dirname($recovery_dst));
    print "Compressing Recovery BaseSystem image (this may take a while) ...\n";
    my $rec_name = recovery_dmg_name($assets);
    my ($hrc, $hout, $herr) = run3('/usr/bin/env', 'M1N1_HELPER=1', "$assets/base/m1n1_helper",
                                   'compress', "$assets/base/$rec_name", $recovery_dst);
    if ($hrc != 0) {
        die "recovery compression failed ($hrc): $herr\n";
    }
    my $orig_size = -s "$assets/base/$rec_name";
    my $dst_size = -s $recovery_dst;
    die "recovery compressed readback size mismatch ($dst_size != $orig_size)\n" unless $dst_size == $orig_size;

    # FinderInfo + bootable flag on System volume
    run_ok('/usr/bin/xattr', '-wx', 'com.apple.FinderInfo',
           '0000000000000000040000000000000000000000000000000000000000000000', $sys_mnt);
    my ($brc, $bout, $berr) = run3("$assets/base/m1n1_helper", 'bootable', $sys_mnt);
    die "mark bootable failed: $berr\n" if $brc != 0;

    # ---- ESP ----
    my $esp_mnt = mount_point($efi_dev);
    make_path("$esp_mnt/m1n1", "$esp_mnt/EFI/BOOT", "$esp_mnt/EFI/EWOKOS");
    run_ok('/bin/cp', "$assets/base/m1n1-boot.bin", "$esp_mnt/m1n1/boot.bin");
    run_ok('/bin/cp', "$app/Contents/Resources/boot.bin", "$esp_mnt/EFI/EWOKOS/boot.bin");
    run_ok('/bin/cp', "$assets/base/finish_1tr.sh", "$esp_mnt/EFI/EWOKOS/finish_1tr.sh");
    chmod(0755, "$esp_mnt/EFI/EWOKOS/finish_1tr.sh");
    my $env = <<"ENV";
VOLUME_NAME='$VOLUME_NAME'
VGID='$vgid'
SYSTEM_UUID='$sys_uuid'
PREBOOT_UUID='$pre_uuid'
ISC_UUID='$isc_uuid'
ESP_DEV='$efi_dev'
BOOT_SHA='$boot_sha'
OWNER='$OWNER'
ENV
    spew_text("$esp_mnt/EFI/EWOKOS/finish-1tr.env", $env, 0644);
    # Optional EwokOS payload directory (BOOTAA64.EFI / KERNEL.BIN / INITRAMFS.IMG)
    if (-d "$assets/payload") {
        run_ok('/usr/bin/ditto', "$assets/payload", $esp_mnt);
    }
    my $stage1_env = <<"ENV";
VOLUME_NAME='$VOLUME_NAME'
VGID='$vgid'
SYSTEM_UUID='$sys_uuid'
PREBOOT_UUID='$pre_uuid'
ESP_DEV='$efi_dev'
OWNER='$OWNER'
ENV
    spew_text("$WORK_DIR/stage1.env", $stage1_env, 0600);
    run_ok('/bin/cp', "$assets/base/stage1_bless.sh", "$WORK_DIR/stage1_bless.sh");
    chmod(0755, "$WORK_DIR/stage1_bless.sh");

    # sync and unmount new volumes cleanly
    run3('/bin/sync');
    for my $m ($esp_mnt, $rec_mnt, $pre_mnt, $data_mnt, $sys_mnt) {
        run3('/usr/sbin/diskutil', 'unmount', $m);
    }
    run3('/bin/sync');
    my $state = {
        status => 'staged',
        model => $model,
        macos => $macos,
        firmware => $fw,
        vgid => $vgid,
        system_uuid => $sys_uuid,
        preboot_uuid => $pre_uuid,
        isc_uuid => $isc_uuid,
        stub_partition => $stub_dev,
        efi_partition => $efi_dev,
        efi_uuid => $efi_uuid,
        efi_label => $EFI_LABEL,
        boot_sha256 => $boot_sha,
        next => 'run stage1_bless.sh on the local terminal',
    };
    spew_text("$WORK_DIR/state.json", JSON::PP->new->pretty->canonical->encode($state), 0644);
    print "\nSTAGE1_STAGED_OK\n";
    print "  Stub partition: $stub_dev, EFI: $efi_dev (label $EFI_LABEL)\n";
    print "  VGID: $vgid\n";
    print "  Next (LOCAL Terminal, not SSH): sudo $WORK_DIR/stage1_bless.sh\n";
    print "  Then shut down, hold Touch ID/power, choose $VOLUME_NAME, run finish_1tr.sh.\n";
}

my $check = 0;
my $apply = 0;
my $assets = '';
my @argv = @ARGV;
while (@argv) {
    my $a = shift @argv;
    if ($a eq '--check') { $check = 1; }
    elsif ($a eq '--apply') { $apply = 1; }
    elsif ($a eq '--assets') { $assets = shift @argv; }
    elsif ($a eq '--work') { $WORK_DIR = shift @argv; }
    else { die "unknown argument: $a\n"; }
}
die "use exactly one of --check or --apply\n" unless $check xor $apply;
die "--assets is required\n" unless $assets;
$assets =~ s{/$}{};

if ($check) {
    my ($model, $macos, $fw, $parts) = check_preconditions($assets, 0);
    printf "STAGE1_CHECK_OK: model=%s macOS=%s firmware=%s macos_apfs=%s(%d bytes)\n",
        $model, $macos, $fw, $parts->[1]->{id}, $parts->[1]->{size};
} else {
    run_apply($assets);
}
