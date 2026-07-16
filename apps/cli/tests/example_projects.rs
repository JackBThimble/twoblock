//! Smoke tests for bundled human-editable example lift projects.

use std::{fs, path::PathBuf};

use analysis::{AnalysisCriteria, AnalysisStatus, analyze};
use project::LiftProject;

#[test]
fn every_bundled_example_analyzes() {
    let examples = example_json_files();

    assert!(
        examples.len() >= 6,
        "expected a useful example set, found {}",
        examples.len()
    );

    for path in examples {
        analyze_example(&path);
    }
}

#[test]
fn named_examples_cover_pass_and_warning_statuses() {
    for (file_name, expected_status) in [
        ("my-lift.json", AnalysisStatus::Pass),
        ("two-leg-offset-cog.json", AnalysisStatus::Pass),
        ("compact-gantry-bull-rigging.json", AnalysisStatus::Pass),
        ("heavy-offset-crawler-pick.json", AnalysisStatus::Pass),
        ("pipe-rack-travel-path.json", AnalysisStatus::Pass),
        ("low-headroom-warning.json", AnalysisStatus::Warning),
    ] {
        let path = examples_dir().join(file_name);
        let analysis = analyze_example(&path);

        assert_eq!(
            analysis.status,
            expected_status,
            "{} returned the wrong status",
            path.display()
        );
    }
}

fn analyze_example(path: &PathBuf) -> analysis::LiftAnalysis {
    let project = LiftProject::read(path)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()));
    let plan = project
        .to_lift_plan()
        .unwrap_or_else(|error| panic!("failed to convert {}: {error}", path.display()));

    let criteria = AnalysisCriteria {
        minimum_sling_angle_deg: project.analysis.minimum_sling_angle_deg,
        ..AnalysisCriteria::default()
    };

    analyze(&plan, criteria)
        .unwrap_or_else(|error| panic!("failed to analyze {}: {error}", path.display()))
}

fn example_json_files() -> Vec<PathBuf> {
    let mut examples = fs::read_dir(examples_dir())
        .expect("failed to list examples directory")
        .map(|entry| {
            entry
                .expect("failed to read examples directory entry")
                .path()
        })
        .filter(|path| {
            path.extension()
                .is_some_and(|extension| extension == "json")
        })
        .collect::<Vec<_>>();

    examples.sort();
    examples
}

fn examples_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples")
}
