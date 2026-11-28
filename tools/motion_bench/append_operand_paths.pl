#!/usr/bin/env perl
# Classify exact, narrow addition paths from host-only Append operand traces.
# Work on binary64 words rather than rounded decimal printouts.
use strict;
use warnings;
use Config;
use JSON::PP;
use Digest::SHA;
use Getopt::Long qw(GetOptions);

$Config{ivsize} >= 8 or die "this analysis requires 64-bit Perl integers\n";
my ($selected_case, $json_path);
GetOptions('case=s' => \$selected_case, 'json=s' => \$json_path) or die "invalid options\n";
@ARGV == 1 or die "usage: perl $0 [--case NAME] [--json FILE] OPERANDS.tsv\n";
my $path = shift;

sub decode_bits {
    my ($bits) = @_;
    $bits =~ /\A[0-9a-f]{16}\z/ or die "bad binary64 encoding: $bits\n";
    my ($high, $low) = unpack('NN', pack('H*', $bits));
    my $exponent = ($high >> 20) & 0x7ff;
    return {
        bits => $bits, high => $high, low => $low, exponent => $exponent,
        sign => $high >> 31, zero => (($high & 0x7fffffff) | $low) == 0,
        finite => $exponent != 0x7ff,
    };
}

# Return the exact signed 32-bit integer on the specified binary grid, or
# undef. Q24.8 and Q16.16 both mean signed 32-bit storage, including sign.
sub on_grid {
    my ($value, $fraction_bits) = @_;
    return 0 if $value->{zero};
    my $exponent = $value->{exponent};
    return undef if $exponent == 0 || $exponent == 0x7ff;
    my $scaled_top = $exponent - 1023 + $fraction_bits;
    return undef if $scaled_top < 0 || $scaled_top > 31;
    my $mantissa = ((($value->{high} & 0xfffff) | 0x100000) << 32) | $value->{low};
    my $shift = 52 - $scaled_top;
    return undef if $mantissa & ((1 << $shift) - 1);
    my $integer = $mantissa >> $shift;
    $integer = -$integer if $value->{sign};
    return undef if $integer < -2147483648 || $integer > 2147483647;
    return $integer;
}

sub fits_pair {
    my ($a, $b, $fraction_bits) = @_;
    my $aa = on_grid($a, $fraction_bits);
    my $bb = on_grid($b, $fraction_bits);
    return 0 unless defined $aa && defined $bb;
    my $sum = $aa + $bb;
    return $sum >= -2147483648 && $sum <= 2147483647;
}

my @classes = qw(zero cancel double integer q24_8 q16_16 general);
my (%sites, %cases, %samples, %examples, %patterns, %total);
my $hash = Digest::SHA->new(256);
open my $input, '<', $path or die "open $path: $!\n";
while (my $line = <$input>) {
    $hash->add($line);
    next if $line =~ /^kind\t/;
    chomp $line;
    my @fields = split /\t/, $line;
    @fields == 9 && $fields[0] eq 'ADD' or die "bad operand record at line $.\n";
    my ($kind, $case, $sample, $site, $a_bits, $b_bits, $sum_bits, $a_text, $b_text) = @fields;
    next if defined $selected_case && $case ne $selected_case;
    my ($a, $b) = (decode_bits($a_bits), decode_bits($b_bits));
    my $class = 'general';
    if ($a->{finite} && $b->{finite}) {
        if ($a->{zero} || $b->{zero}) {
            $class = 'zero';
        } elsif ($a->{sign} != $b->{sign} && $a->{low} == $b->{low} &&
                 ($a->{high} & 0x7fffffff) == ($b->{high} & 0x7fffffff)) {
            $class = 'cancel';
        } elsif ($a_bits eq $b_bits && $a->{exponent} > 0 && $a->{exponent} < 2046) {
            $class = 'double';  # Exact exponent increment; no significand alignment.
        } elsif (fits_pair($a, $b, 0)) {
            $class = 'integer';
        } elsif (fits_pair($a, $b, 8)) {
            $class = 'q24_8';
        } elsif (fits_pair($a, $b, 16)) {
            $class = 'q16_16';
        }
    }
    ++$total{count}; ++$total{$class};
    ++$sites{$site}{count}; ++$sites{$site}{$class};
    ++$cases{$case}{count}; ++$cases{$case}{$class};
    $samples{$case}{$sample} = 1;
    if (@{ $examples{$site}{$class} // [] } < 3) {
        push @{ $examples{$site}{$class} }, {
            case => $case, sample => $sample, lhs => $a_text, rhs => $b_text,
            lhs_bits => $a_bits, rhs_bits => $b_bits, result_bits => $sum_bits,
        };
    }
    if (!$a->{zero} && !$b->{zero} && $a->{exponent} > 0 && $a->{exponent} < 0x7ff &&
        $b->{exponent} > 0 && $b->{exponent} < 0x7ff) {
        ++$patterns{normal_nonzero};
        ++$patterns{same_sign_nonzero} if $a->{sign} == $b->{sign};
        my $gap = abs($a->{exponent} - $b->{exponent});
        my $bin = $gap == 0 ? '0' : $gap <= 4 ? '1-4' : $gap <= 16 ? '5-16' :
                  $gap <= 31 ? '17-31' : $gap <= 54 ? '32-54' : '55+';
        ++$patterns{exponent_gap}{$bin};
        ++$patterns{result_is_operand_nonzero} if $sum_bits eq $a_bits || $sum_bits eq $b_bits;
    }
}
close $input or die "close $path: $!\n";
$total{count} or die "no matching operand records\n";

sub print_row {
    my ($name, $counts) = @_;
    printf "| %s | %d |", $name, $counts->{count};
    for my $class (@classes) {
        printf " %.2f%% |", 100 * ($counts->{$class} // 0) / $counts->{count};
    }
    print "\n";
}
print "Exact-path classes are exclusive: zero, cancellation, identical normal operands, signed-int32, Q24.8, Q16.16, general.\n";
print "Grid classes require both operands AND their sum to fit; they do not quantize operands.\n\n";
print "| Site | Calls | Zero | Cancel | Double | Integer | Q24.8 extra | Q16.16 extra | General |\n";
print "|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
print_row($_, $sites{$_}) for sort keys %sites;
print_row('ALL', \%total);
print "\n| Case | Calls | Zero | Cancel | Double | Integer | Q24.8 extra | Q16.16 extra | General |\n";
print "|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
print_row($_, $cases{$_}) for sort keys %cases;
print "\nGeneral-path examples (first pair per site):\n";
for my $site (sort keys %examples) {
    my $example = $examples{$site}{general}[0] // next;
    printf "%s: %s sample %d: %s + %s\n", $site,
        @{$example}{qw(case sample lhs rhs)};
}
if (defined $json_path) {
    my %sample_counts = map { $_ => scalar keys %{ $samples{$_} } } keys %samples;
    my $record = {
        trace => $path, trace_sha256 => $hash->hexdigest, selected_case => $selected_case,
        class_order => \@classes, total => \%total, sites => \%sites, cases => \%cases,
        samples_per_case => \%sample_counts, examples => \%examples, patterns => \%patterns,
    };
    open my $output, '>', $json_path or die "open $json_path: $!\n";
    print {$output} JSON::PP->new->canonical->pretty->encode($record);
    close $output or die "close $json_path: $!\n";
    print STDERR "Recorded $json_path\n";
}
