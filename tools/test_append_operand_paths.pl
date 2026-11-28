#!/usr/bin/env perl
use strict;
use warnings;
use Test::More;
use File::Temp qw(tempdir);
use FindBin qw($Bin);
use JSON::PP;

my $directory = tempdir(CLEANUP => 1);
my $trace = "$directory/operands.tsv";
my $record_path = "$directory/paths.json";
open my $output, '>', $trace or die $!;
print {$output} "kind\tcase\tsample\tsite\tlhs_bits\trhs_bits\tresult_bits\tlhs\trhs\n";
my @pairs = (
    ['8000000000000000', '0000000000000000', 'zero'],
    ['3ff0000000000000', 'bff0000000000000', 'cancel'],
    ['3fe0000000000000', '3fe0000000000000', 'double'],
    ['3ff0000000000000', '4000000000000000', 'integer'],
    ['c1e0000000000000', '3ff0000000000000', 'integer'], # INT32_MIN + 1
    ['3fe0000000000000', '3fd0000000000000', 'q24_8'],
    ['3ef0000000000000', '3f00000000000000', 'q16_16'], # 2^-16 + 2^-15
    ['41dfffffffc00000', '3ff0000000000000', 'general'], # INT32_MAX + 1
    ['415fffffffc00000', '3f70000000000000', 'general'], # Q24.8 maximum + 2^-8
    ['7ff0000000000000', 'fff0000000000000', 'general'],
);
my %expected;
for my $index (0 .. $#pairs) {
    my ($a, $b, $class) = @{ $pairs[$index] };
    ++$expected{$class};
    print {$output} join("\t", 'ADD', 'fixture', $index, 'site', $a, $b,
                        '0000000000000000', 'decimal-is-not-used', 'nor-is-this'), "\n";
}
close $output or die $!;
open my $run, '-|', $^X, "$Bin/motion_bench/append_operand_paths.pl",
    '--json', $record_path, $trace or die $!;
my $summary = do { local $/; <$run> };
ok(close($run), 'analysis succeeds');
open my $record_file, '<', $record_path or die $!;
my $record = decode_json(do { local $/; <$record_file> });
is($record->{total}{count}, scalar @pairs, 'all records counted');
for my $class (sort keys %expected) {
    is($record->{total}{$class}, $expected{$class}, "$class classification");
}
is($record->{samples_per_case}{fixture}, scalar @pairs, 'sample labels retained');
like($summary, qr/Exact-path classes are exclusive/, 'reports exclusive accounting');
done_testing();
