#!/usr/bin/env perl
# Compare complete optimized-planner runs, weighting each measured sample once.
use strict;
use warnings;
use JSON::PP;
use Digest::SHA qw(sha256_hex);
use Getopt::Long qw(GetOptions);

my ($record, $allow_subset);
GetOptions('record=s' => \$record, 'allow-subset' => \$allow_subset) or die "invalid options\n";
@ARGV == 2 or die "usage: perl $0 [--allow-subset] [--record FILE.json] BEFORE_DIRECTORY AFTER_DIRECTORY\n";
my $json = JSON::PP->new->canonical;

sub load_json {
    my ($path) = @_;
    open my $input, '<', $path or die "open $path: $!\n";
    my $text = do { local $/; <$input> };
    close $input or die "close $path: $!\n";
    return (decode_json($text), $text);
}

my (@runs, @counts, @manifest_hashes);
for my $directory (@ARGV) {
    my ($manifest, $manifest_text) = load_json("$directory/manifest.json");
    my ($groups, $text) = load_json("$directory/motion.json");
    $manifest->{full_workload} || $allow_subset or die "$directory: not a full workload\n";
    $manifest->{json_sha256} eq sha256_hex($text)
        or die "$directory: counts do not match manifest\n";
    $json->encode($manifest->{solvers}) eq '["candidate"]'
        or die "$directory: expected optimized-only results\n";
    push @manifest_hashes, sha256_hex($manifest_text);
    push @runs, $manifest;
    push @counts, $groups;
}
for my $field (qw(full_workload cases case_names case_indices samples digests harness_sources bench_sha256)) {
    $json->encode($runs[0]{$field}) eq $json->encode($runs[1]{$field})
        or die "runs differ in $field\n";
}

my $workload_header = 'test/support/MotionBenchCases.h';
$runs[0]{sources}{$workload_header} eq $runs[1]{sources}{$workload_header}
    or die "runs use different shared workload definitions\n";

print "Scope: selected cases only; not a full-workload result\n\n" unless $runs[0]{full_workload};
printf "| Case | Before cycles/sample | After cycles/sample | Reduction |\n";
printf "|---|---:|---:|---:|\n";
my ($before_total, $after_total, $before_insns, $after_insns, $samples) = (0, 0, 0, 0, 0);
for my $case (@{ $runs[0]{case_names} }) {
    my $key = "$case-candidate";
    my ($before, $after) = map { $_->{$key} // die "missing $key\n" } @counts;
    $before->{n} == $runs[0]{samples} && $after->{n} == $before->{n}
        or die "$case: wrong sample count\n";
    $before->{cycles}{ws} == $after->{cycles}{ws}
        or die "$case: different flash wait states\n";
    my ($b, $a) = ($before->{cycles}{mean_est}, $after->{cycles}{mean_est});
    printf "| %s | %.2f | %.2f | %.2f%% |\n", $case, $b, $a, 100 * (1 - $a / $b);
    $before_total += $b * $before->{n};
    $after_total += $a * $after->{n};
    $before_insns += $before->{mean} * $before->{n};
    $after_insns += $after->{mean} * $after->{n};
    $samples += $before->{n};
}
printf "\nSamples: %d\n", $samples;
printf "Total modeled cycles: %.0f -> %.0f (%.2f%% fewer; %.4fx speedup)\n",
    $before_total, $after_total, 100 * (1 - $after_total / $before_total),
    $before_total / $after_total;
printf "Total instructions: %.0f -> %.0f (%.2f%% fewer)\n",
    $before_insns, $after_insns, 100 * (1 - $after_insns / $before_insns);
printf "Candidate digest: %s\n", $json->encode($runs[0]{digests});

if (defined $record) {
    my %builds;
    for my $index (0, 1) {
        my %summaries;
        for my $name (keys %{ $counts[$index] }) {
            my %summary = %{ $counts[$index]{$name} };
            delete $summary{series};  # Full count JSON is identified by its hash.
            $summaries{$name} = \%summary;
        }
        $builds{$index ? 'after' : 'before'} = {
            manifest => $runs[$index], manifest_sha256 => $manifest_hashes[$index],
            groups => \%summaries,
        };
    }
    my $result = {
        builds => \%builds, samples => $samples,
        before_cycles => $before_total, after_cycles => $after_total,
        before_instructions => $before_insns, after_instructions => $after_insns,
        cycle_reduction_percent => 100 * (1 - $after_total / $before_total),
        speedup => $before_total / $after_total,
    };
    open my $output, '>', $record or die "open $record: $!\n";
    print {$output} $json->pretty->encode($result);
    close $output or die "close $record: $!\n";
    print "Recorded $record\n";
}
