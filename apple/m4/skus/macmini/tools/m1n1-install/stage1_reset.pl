#!/usr/bin/perl
# Remove a staged direct-m1n1 EwokOS stub + ESP and restore the stock
# 3-partition macOS layout so stage1_install.pl can run again cleanly.
# Run on macOS as root from a LOCAL Terminal (needs /dev/tty for owner auth).
#
# Usage:
#   sudo perl stage1_reset.pl --check
#   sudo perl stage1_reset.pl --apply
use strict;
use warnings;
use JSON::PP qw(decode_json encode_json);
use File::Temp qw(tempfile);
use IPC::Open3;
use Symbol qw(gensym);
use File::Path qw(make_path remove_tree);
use File::Basename qw(dirname);
use POSIX qw(strftime);

my $OWNER = $ENV{SUDO_USER} || $ENV{USER} || getpwuid($<) || 'root';
my ($pw_name, $pw_passwd, $pw_uid, $pw_gid, $pw_quota, $pw_comment, $pw_gecos, $pw_dir) = getpwnam($OWNER);
my $USER_HOME = $pw_dir || $ENV{HOME} || '/tmp';
$USER_HOME =~ s{/$}{};
my $WORK_DIR = "$USER_HOME/ewokos-m1n1-install";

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
    return ($? >> 8, $so, $se);
}

sub run_ok {
    my (@cmd) = @_;
    my ($rc, $so, $se) = run3(@cmd);
    die sprintf("command failed (%d): %s\n%s%s\n", $rc, join(' ', @cmd), $so, $se) if $rc != 0;
    return ($so, $se);
}

sub slurp_text {
    my ($p) = @_;
    open(my $fh, '<', $p) or die "open $p: $!\n";
    local $/;
    my $d = <$fh>;
    close $fh;
    return $d // '';
}

sub json_from_plist_text {
    my ($xml) = @_;
    my ($fh, $tmp) = tempfile('m1n1-plist-XXXXXX', SUFFIX => '.plist');
    binmode($fh); print $fh $xml; close $fh;
    my ($rc, $out, $err) = run3('/usr/bin/plutil', '-convert', 'json', '-o', '-', $tmp);
    unlink($tmp);
    die "plutil json failed: $err\n" if $rc != 0;
    return decode_json($out);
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
    my ($me) = grep { ($_->{DeviceIdentifier} // '') eq $disk } @{$d->{AllDisksAndPartitions} || []};
    die "disk $disk not found\n" unless $me;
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
    return sort { $a->{offset} <=> $b->{offset} } @parts;
}

sub apfs_list {
    my ($rc, $out, $err) = run3('/usr/sbin/diskutil', 'apfs', 'list', '-plist');
    die "diskutil apfs list failed: $out $err\n" if $rc != 0;
    return json_from_plist_text($out);
}

sub container_for_store {
    my ($store) = @_;
    for my $c (@{apfs_list()->{Containers} || []}) {
        return $c if ($c->{DesignatedPhysicalStore} // '') eq $store;
    }
    return undef;
}

sub role_has {
    my ($v, $role) = @_;
    return scalar(grep { $_ eq $role } @{$v->{Roles} || []});
}

sub check_state {
    die "state file missing: $WORK_DIR/state.json\n" unless -f "$WORK_DIR/state.json";
    my $st = decode_json(slurp_text("$WORK_DIR/state.json"));
    for my $k (qw(vgid system_uuid efi_uuid)) {
        die "state.json missing $k\n" unless ($st->{$k} // '') =~ /\S/;
    }
    return $st;
}

sub check_host {
    my ($st) = @_;
    die "must run as root\n" unless $> == 0;
    my $model = `sysctl -n hw.model 2>/dev/null`; chomp $model;
    die "wrong model: $model (expected Mac16,10)\n" unless $model eq 'Mac16,10';
    my $osenv = `sysctl -n hw.osenvironment 2>/dev/null`; chomp $osenv;
    die "run this from normal macOS, not Recovery ($osenv)\n" if $osenv eq 'recoveryos';
    die "SystemVersion.plist not found; not running macOS?\n"
        unless -f '/System/Library/CoreServices/SystemVersion.plist';
    my @parts = disk_partitions('disk0');
    # disk0sN identifiers can change across reboots: locate the stub container
    # by its APFS System volume UUID / VGID, not a saved device string.
    my $stub_store = '';
    for my $c (@{apfs_list()->{Containers} || []}) {
        for my $v (@{$c->{Volumes} || []}) {
            my $vu = $v->{APFSVolumeUUID} // '';
            my $role = join(',', @{$v->{Roles} || []});
            if (lc($vu) eq lc($st->{system_uuid}) || ($role eq 'System' && ($v->{Name} // '') eq 'EwokOS')) {
                $stub_store = $c->{DesignatedPhysicalStore} // '';
                last;
            }
        }
        last if $stub_store;
    }
    die "EwokOS stub container not found by System UUID/VGID\n" unless $stub_store;
    my ($stub) = grep { $_->{id} eq $stub_store } @parts;
    die "stub physical store $stub_store not found in disk0 partitions\n" unless $stub;
    die "stub partition content changed: $stub->{content}\n" unless $stub->{content} eq 'Apple_APFS';
    my @mac = grep { $_->{content} eq 'Apple_APFS' && $_->{id} ne $stub->{id} && $_->{offset} < $stub->{offset} } @parts;
    die "macOS APFS partition not uniquely found before stub (got " . join(',', map { $_->{id}.':'.$_->{content} } @parts) . ")\n" unless @mac == 1;
    die "stub partition is not adjacent after macOS APFS\n"
        if $stub->{offset} < $mac[0]->{offset} + $mac[0]->{size};
    $st->{stub_partition} = $stub->{id};
    my ($efi) = grep { $_->{content} eq 'EFI' && lc($_->{uuid} // '') eq lc($st->{efi_uuid} // '') } @parts;
    if (!$efi) {
        ($efi) = grep { defined($st->{efi_partition}) && $_->{id} eq $st->{efi_partition} && $_->{content} eq 'EFI' } @parts;
    }
    die "EFI partition for EwokOS not found\n" unless $efi;
    die "EFI partition UUID mismatch (expected $st->{efi_uuid}, got $efi->{uuid})\n"
        if lc($efi->{uuid} // '') ne lc($st->{efi_uuid} // '');
    # check no registered custom boot object
    my ($brc, $bout, $berr) = run3('/usr/bin/bputil', '-d', '-v', $st->{vgid});
    if ($brc == 0) {
        my $registered = 0;
        for my $line (split /\n/, $bout) {
            if ($line =~ /\(coih\):/ && $line !~ /absent/i) { $registered = 1; }
        }
        if ($registered && !$ENV{EWOKOS_ALLOW_RESET_REGISTERED}) {
            die "custom boot object is registered for VGID $st->{vgid}; refuse automatic reset\n";
        }
        print "NOTE: custom boot object is registered for VGID $st->{vgid}; proceeding because EWOKOS_ALLOW_RESET_REGISTERED=1\n" if $registered;
    } else {
        print "WARNING: cannot read bputil policy for $st->{vgid}: $bout$berr\n";
    }
    return ($st, \@parts, $mac[0], $stub, $efi);
}

sub prompt_owner {
    open(my $tty, '+<', '/dev/tty') or die "open /dev/tty: $! (run from local Terminal)\n";
    my $user = $OWNER;
    print $tty "Volume Owner short username [$user]: ";
    my $line = <$tty>; chomp $line if defined $line;
    $user = $line if defined($line) && $line ne '';
    my $pass = '';
    while (!length $pass) {
        print $tty "Volume Owner password (not echoed): ";
        system('stty', '-f', '/dev/tty', '-echo');
        $pass = <$tty>; $pass = '' unless defined $pass; chomp $pass;
        system('stty', '-f', '/dev/tty', 'echo');
        print $tty "\n";
        print $tty "empty password; re-enter.\n" unless length $pass;
    }
    close $tty;
    return ($user, $pass);
}

sub apply_reset {
    my ($st) = @_;
    my ($st2, $parts, $macpart, $stub, $efi) = check_host($st);

    # locate macOS System volume/group
    my $mac_container = container_for_store($macpart->{id});
    die "macOS container not found for $macpart->{id}\n" unless $mac_container;
    my ($mac_sys) = grep { role_has($_, 'System') } @{$mac_container->{Volumes} || []};
    die "macOS System volume not found\n" unless $mac_sys;
    my $mac_sys_dev = $mac_sys->{DeviceIdentifier};
    my $mac_info = device_info($mac_sys_dev);
    my $mac_vgid = $mac_info->{APFSVolumeGroupID} // '';
    die "macOS VGID missing\n" unless $mac_vgid =~ /^[0-9A-Fa-f-]{36}$/;

    my ($rc, $out, $err);
    my $tries = 0;
    while (1) {
        $tries++;
        my ($owner, $password) = prompt_owner();
        print "Restoring macOS as default startup volume ...\n";
        ($rc, $out, $err) = run3_with_stdin($password, '/usr/sbin/bless', '--setBoot',
            '--device', "/dev/$mac_sys_dev", '--user', $owner, '--stdinpass');
        undef $password;
        last if $rc == 0;
        die "bless back to macOS failed after $tries attempts: $out $err\n" if $tries >= 5;
        print "bless failed (wrong username/password?): $out $err" . "Please re-enter.\n";
    }
    my ($nrc, $nout) = run3('/usr/sbin/nvram', '-p');
    my ($bv) = $nout =~ /^boot-volume[ \t]+(\S+)/m;
    my ($sel) = defined($bv) ? (split /:/, $bv)[-1] : ('');
    die "default boot volume after bless is '$sel', expected macOS VGID '$mac_vgid'\n"
        if lc($sel) ne lc($mac_vgid);
    print "macOS default boot volume restored: $sel\n";

    # unmount stub volumes and ESP
    my $stub_container = container_for_store($stub->{id});
    if ($stub_container) {
        for my $v (@{$stub_container->{Volumes} || []}) {
            my $dev = $v->{DeviceIdentifier};
            my $info = device_info($dev);
            if (($info->{MountPoint} // '') ne '') {
                run3('/usr/sbin/diskutil', 'unmount', 'force', $dev);
            }
        }
    }
    run3('/usr/sbin/diskutil', 'unmount', 'force', $efi->{id});

    print "Deleting stub APFS container $stub->{id} ...\n";
    ($rc, $out, $err) = run3('/usr/sbin/diskutil', 'apfs', 'deleteContainer', $stub->{id});
    die "deleteContainer failed: $out $err\n" if $rc != 0;
    my @after = disk_partitions('disk0');
    my ($still_efi) = grep { $_->{content} eq 'EFI' && lc($_->{uuid} // '') eq lc($st->{efi_uuid} // '') } @after;
    if ($still_efi) {
        print "Removing EFI partition $still_efi->{id} ...\n";
        ($rc, $out, $err) = run3('/usr/sbin/diskutil', 'eraseVolume', 'free', 'none', $still_efi->{id});
        die "eraseVolume EFI failed: $out $err\n" if $rc != 0;
    }
    my @remaining = disk_partitions('disk0');
    my @expect = ('Apple_APFS_ISC', 'Apple_APFS', 'Apple_APFS_Recovery');
    # EwokOS ext3 rootfs may sit between macOS APFS and Recovery; keep it
    my @expect_linux = ('Apple_APFS_ISC', 'Apple_APFS', 'Linux Filesystem', 'Apple_APFS_Recovery');
    my @actual = map { $_->{content} } @remaining;
    my $has_linux = join(',', @actual) eq join(',', @expect_linux);
    die "unexpected partitions after removal: @actual\n"
        unless $has_linux || join(',', @actual) eq join(',', @expect);
    if (!$has_linux) {
        print "Expanding macOS APFS container ...\n";
        ($rc, $out, $err) = run3('/usr/sbin/diskutil', 'apfs', 'resizeContainer', $macpart->{id}, '0');
        die "resizeContainer 0 failed: $out $err\n" if $rc != 0;
    } else {
        print "Keeping Linux Filesystem partition and its trailing free gap for reinstall ...\n";
    }
    my @final = disk_partitions('disk0');
    my @fcontents = map { $_->{content} } @final;
    my $flayout = join(',', @fcontents);
    die "final layout not stock 3 (or 4 with Linux) partitions: @fcontents\n"
        unless $flayout eq join(',', @expect) || $flayout eq join(',', @expect_linux);
    for my $p (@final) { printf "  %s %s offset=%d size=%d\n", $p->{id}, $p->{content}, $p->{offset}, $p->{size}; }
    my $stamp = strftime('%Y%m%d-%H%M%S', localtime());
    my $bak = "$WORK_DIR.bak-$stamp";
    rename($WORK_DIR, $bak) or die "cannot archive $WORK_DIR to $bak: $!\n";
    print "RESET_OK: macOS layout restored (Linux rootfs kept) ; old workdir archived at $bak\n";
}

sub run3_with_stdin {
    my ($stdin_data, @cmd) = @_;
    local $SIG{PIPE} = 'IGNORE';
    my $err = gensym;
    my ($in, $out);
    my $pid = eval { open3($in, $out, $err, @cmd) };
    if ($@) { return (-1, '', "exec failed: $@"); }
    binmode($in); print $in $stdin_data; close $in;
    local $/;
    my $so = <$out> // '';
    my $se = <$err> // '';
    waitpid($pid, 0);
    return ($? >> 8, $so, $se);
}

my $check = 0; my $apply = 0;
while (@ARGV) {
    my $a = shift @ARGV;
    if ($a eq '--check') { $check = 1; }
    elsif ($a eq '--apply') { $apply = 1; }
    elsif ($a eq '--work') { $WORK_DIR = shift @ARGV; }
    else { die "unknown argument: $a\n"; }
}
die "use exactly one of --check or --apply\n" unless $check xor $apply;
my $state = check_state();
if ($check) {
    my ($st, $parts, $macpart, $stub, $efi) = check_host($state);
    printf "RESET_CHECK_OK: stub=%s efi=%s vgid=%s; ready to restore macOS layout\n",
        $stub->{id}, $efi->{id}, $st->{vgid};
} else {
    apply_reset($state);
}
