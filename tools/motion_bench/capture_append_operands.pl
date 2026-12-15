#!/usr/bin/env perl
# Print host-only operands without contaminating timed QEMU measurements.
use strict;
use warnings;
use FindBin qw($Bin);
use Cwd qw(abs_path);
use File::Path qw(make_path);
use Getopt::Long qw(GetOptions);

my @defines;
GetOptions('define=s@' => \@defines) or die "invalid options\n";
for my $define (@defines) {
    $define =~ /\A[A-Za-z_]\w*=[0-9]+\z/ or die "expected NAME=INTEGER: $define\n";
}
@ARGV <= 1 or die "usage: perl $0 [--define NAME=INTEGER] [OUTPUT_DIRECTORY]\n";
my $directory = shift // '/tmp/append-operands';
make_path($directory);
$directory = abs_path($directory);
my $root = abs_path("$Bin/../..");
my $firmware = "$root/firmware";
my $compiler = $ENV{CC} // 'cc';
my $binary = "$directory/probe";
my @command = (
    $compiler, '-std=c11', '-O2', '-fno-fast-math', '-ffp-contract=off',
    '-DMOTION_TRACE_APPEND_ADDS=1', '-DANALOG_SERVO_NATIVE_TEST=1',
    "-I$firmware/include", "-I$firmware/test/support",
    "$firmware/test/support/append_operand_probe_main.c",
    map { "$firmware/src/$_" } qw(MotionReference.c MotionRoots.c IntSqrt.c)
);
push @command, map { "-D$_" } @defines;
system(@command, '-lm', '-o', $binary) == 0 or die "host compilation failed\n";

my $trace_path = "$directory/operands.tsv";
my $audit_path = "$directory/audit.tsv";
open my $operands, '>', $trace_path or die "open $trace_path: $!\n";
open my $audit, '>', $audit_path or die "open $audit_path: $!\n";
print {$operands} "kind\tcase\tsample\tsite\tlhs_bits\trhs_bits\tresult_bits\tlhs\trhs\n";
open my $run, '-|', $binary or die "run $binary: $!\n";
while (my $line = <$run>) {
    if ($line =~ /^ADD\t/) {
        print {$operands} $line;
    } else {
        print {$audit} $line;
    }
}
my $passed = close $run;
close $operands or die "close $trace_path: $!\n";
close $audit or die "close $audit_path: $!\n";
print "Wrote $trace_path\nWrote $audit_path\n";
$passed or die "planner audit failed; inspect $audit_path\n";
