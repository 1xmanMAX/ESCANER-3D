pub(crate) fn multinomial_sample<R: rand::Rng + ?Sized>(
    rng: &mut R,
    weights: &[f32],
    n: u32,
) -> Vec<i32> {
    rand::seq::index::sample_weighted(
        rng,
        weights.len(),
        |i| {
            if weights[i].is_finite() && weights[i] >= 0.0 {
                weights[i]
            } else {
                0.0
            }
        },
        n as usize,
    )
    .unwrap_or_else(|_| {
        panic!(
            "Failed to sample from weights. Counts: {} Infinities: {} NaN: {}",
            weights.len(),
            weights.iter().filter(|x| x.is_infinite()).count(),
            weights.iter().filter(|x| x.is_nan()).count()
        )
    })
    .iter()
    .map(|x| x as i32)
    .collect()
}

