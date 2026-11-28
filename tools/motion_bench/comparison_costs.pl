#!/usr/bin/env perl
# Count outermost soft-double comparison chains in an ittybench flamegraph.
# A comparison helper may call another comparison helper. Count the outer
# frame's inclusive cost once, not the sum of all nested frame widths.
use strict;
use warnings;
use JSON::PP;

@ARGV or die "usage: perl $0 FLAMEGRAPH.html [FLAMEGRAPH.html ...]\n";

sub is_comparison {
    my ($name) = @_;
    return $name =~ /\A(?:
        __aeabi_(?:dcmp\w+|cdr?cmp\w+)
        | __(?:cmp|eq|ne|ge|gt|le|lt|unord)df2
    )\z/x;
}

sub visit {
    my ($node, $inside_comparison, $caller, $totals) = @_;
    my $comparison = is_comparison($node->{name});

    if ($comparison && !$inside_comparison) {
        $totals->{$caller}{cycles} += $node->{value};
        $totals->{$caller}{calls} += $node->{count};
    }

    # Preserve the non-comparison caller through a helper chain. Once inside
    # that chain, descendants must not start another inclusive cost account.
    my $next_caller = $comparison ? $caller : $node->{name};
    for my $child (@{ $node->{children} // [] }) {
        visit($child, $inside_comparison || $comparison, $next_caller, $totals);
    }
}

for my $path (@ARGV) {
    open my $input, '<', $path or die "open $path: $!\n";
    my $html = do { local $/; <$input> };
    close $input or die "close $path: $!\n";
    my $marker = 'const data=';
    my $offset = index($html, $marker);
    $offset >= 0 or die "$path: missing ittybench flamegraph data\n";
    my ($tree) = JSON::PP->new->decode_prefix(
        substr($html, $offset + length($marker))
    );

    my %callers;
    visit($tree, 0, 'ROOT', \%callers);
    my ($cycles, $calls) = (0, 0);
    for my $caller (values %callers) {
        $cycles += $caller->{cycles};
        $calls += $caller->{calls};
    }

    printf "\n%s\n", $path;
    printf "Marked cycles: %d\n", $tree->{value};
    printf "Outermost comparison cycles: %d (%.2f%%); calls: %d\n",
        $cycles, 100 * $cycles / $tree->{value}, $calls;
    printf "%-28s %14s %10s\n", 'Caller', 'Cycles', 'Calls';
    for my $name (sort {
        $callers{$b}{cycles} <=> $callers{$a}{cycles} || $a cmp $b
    } keys %callers) {
        printf "%-28s %14d %10d\n", $name,
            $callers{$name}{cycles}, $callers{$name}{calls};
    }
}
