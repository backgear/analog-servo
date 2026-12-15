#!/usr/bin/env perl
# Check exact finite/infinite results and signed zeros against Integrate.
use strict;
use warnings;
use FindBin qw($Bin);
use Cwd qw(abs_path);
use File::Temp qw(tempdir);

@ARGV == 0 or die "usage: perl $0\n";
my $firmware = abs_path("$Bin/../../firmware");
my $directory = tempdir(CLEANUP => 1);
my $binary = "$directory/check";
my $compiler = $ENV{CC} // 'cc';
my @command = (
    $compiler, '-std=c11', '-O2', '-fno-fast-math', '-ffp-contract=off',
    '-DANALOG_SERVO_NATIVE_TEST=1', '-DMOTION_ZERO_INTEGRATE=1',
    "-I$firmware/include", "$firmware/test/support/zero_integration_check_main.c",
    "$firmware/src/MotionRoots.c", "$firmware/src/IntSqrt.c", '-lm', '-o', $binary,
);
system(@command) == 0 or die "host compilation failed\n";
system($binary) == 0 or die "zero-term integration check failed\n";
