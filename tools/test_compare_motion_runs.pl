#!/usr/bin/env perl
use strict;
use warnings;
use Test::More;
use File::Temp qw(tempdir);
use FindBin qw($Bin);
use JSON::PP;
use Digest::SHA qw(sha256_hex);
use IPC::Open3;
use Symbol qw(gensym);

my $directory = tempdir(CLEANUP => 1);
my ($before, $after) = ("$directory/before", "$directory/after");
mkdir $before or die $!;
mkdir $after or die $!;
my $json = JSON::PP->new->canonical;
sub write_json {
    my ($path, $value) = @_;
    my $text = $json->encode($value);
    open my $output, '>', $path or die $!;
    print {$output} $text;
    close $output or die $!;
    return $text;
}
sub fixture {
    my ($path, $full, $cycles) = @_;
    my $text = write_json("$path/motion.json", {
        'case-candidate' => {n => 2, mean => 50, cycles => {mean_est => $cycles, ws => 1}},
    });
    my $manifest = {
        full_workload => $full ? JSON::PP::true : JSON::PP::false,
        cases => 1, case_names => ['case'], case_indices => [0], samples => 2,
        solvers => ['candidate'], digests => [123], harness_sources => {harness => 'same'},
        bench_sha256 => 'same', json_sha256 => sha256_hex($text),
        sources => {'test/support/MotionBenchCases.h' => 'same'},
    };
    write_json("$path/manifest.json", $manifest);
    return $manifest;
}
sub run_comparison {
    my (@options) = @_;
    my $error = gensym;
    my $pid = open3(undef, my $output, $error, $^X,
                   "$Bin/motion_bench/compare_runs.pl", @options, $before, $after);
    my $text = do { local $/; <$output> } // '';
    $text .= do { local $/; <$error> } // '';
    waitpid($pid, 0);
    return ($? >> 8, $text);
}
fixture($before, 0, 100);
fixture($after, 0, 80);
my ($status, $text) = run_comparison();
ok($status != 0, 'subsets rejected by default');
like($text, qr/not a full workload/, 'default failure explains scope');
($status, $text) = run_comparison('--allow-subset');
is($status, 0, 'explicit subset comparison succeeds');
like($text, qr/selected cases only/, 'subset output cannot be mistaken for full workload');
like($text, qr/200 -> 160/, 'weights each measured sample once');

for my $field (qw(digests harness_sources case_indices bench_sha256)) {
    my $manifest = fixture($after, 0, 80);
    $manifest->{$field} = 'different';
    write_json("$after/manifest.json", $manifest);
    ($status, $text) = run_comparison('--allow-subset');
    ok($status != 0, "subset mode still rejects changed $field");
    like($text, qr/differ in $field/, "validates $field");
}
fixture($before, 1, 100);
fixture($after, 1, 80);
($status, $text) = run_comparison('--record', "$directory/result.json");
is($status, 0, 'complete workloads still work without subset option');
open my $record, '<', "$directory/result.json" or die $!;
my $result = decode_json(do { local $/; <$record> });
is($result->{cycle_reduction_percent}, 20, 'records aggregate reduction');
is($result->{samples}, 2, 'records sample count');
done_testing();
