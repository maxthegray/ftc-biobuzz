# Convenience targets for the day-to-day Control Hub workflow.
# Run `make` (or `make help`) to list everything.

HUB_IP   ?= 192.168.43.1
HUB_PORT ?= 5555
GRADLE   ?= ./gradlew

# Gradle here only runs on JDK 17; don't let a newer default `java` break the build.
ifeq ($(JAVA_HOME),)
  JAVA_HOME := $(shell /usr/libexec/java_home -v 17 2>/dev/null)
  export JAVA_HOME
endif
HUB      := tools/hub-connect.sh $(HUB_IP) $(HUB_PORT)

# `make pull-logs 5` passes 5 as the count; `make pull-logs N=5` works too.
ifeq (pull-logs,$(firstword $(MAKECMDGOALS)))
  N ?= $(word 2,$(MAKECMDGOALS))
  $(eval $(word 2,$(MAKECMDGOALS)):;@:)
endif

.DEFAULT_GOAL := help

help: ## Show this help
	@awk 'BEGIN {FS = ":.*?## "} /^[a-zA-Z_-]+:.*?## / {printf "  \033[36m%-18s\033[0m %s\n", $$1, $$2}' $(MAKEFILE_LIST)

## --- Build ---------------------------------------------------------------

build: ## Compile + type-check, no install
	$(GRADLE) :TeamCode:assembleDebug

test: ## Run all host tests (TeamCode, log tools, Black Box)
	$(GRADLE) :TeamCode:testDebugUnitTest
	python3 -m unittest tools/logs/test_analyze_wpilog.py tools/logs/test_watch_logs.py tools/blackbox/test_log_viewer.py \
		tools/blackbox/test_traction.py tools/blackbox/test_battery.py \
		tools/blackbox/test_match_video.py tools/blackbox/test_export_matches.py
	@if command -v node >/dev/null 2>&1; then node --test tools/blackbox/viewer/core.test.mjs; \
	else echo "node not found; skipping Black Box JS tests"; fi

## --- Deploy --------------------------------------------------------------

deploy: ## Deploy, picking full install or hot reload from what changed
	@tools/deploy/deploy.sh auto $(GRADLE) $(HUB_IP) $(HUB_PORT)

install: ## Force a full APK install
	@tools/deploy/deploy.sh full $(GRADLE) $(HUB_IP) $(HUB_PORT)

hot: ## Force a Sloth hot reload (~1s, teamcode only)
	@tools/deploy/deploy.sh hot $(GRADLE) $(HUB_IP) $(HUB_PORT)

## --- Robot ---------------------------------------------------------------

connect: ## Wait until a Control Hub is connected (USB or Wi-Fi)
	@$(HUB) && echo "Control Hub connected"

scrcpy: ## Mirror the Control Hub's screen
	@$(HUB)
	scrcpy

limelight: ## Show the Limelight's live video at http://127.0.0.1:5800 (through adb)
	@$(HUB)
	python3 tools/limelight-view.py

## --- Flight logs ---------------------------------------------------------

pull-logs: ## Pull the newest N logs into ./robot-logs (`make pull-logs 5`; default all 30)
	@tools/logs/pull-logs.sh "$(N)" $(HUB_IP) $(HUB_PORT)

watch: ## Pull and sum up each run as it ends, until Ctrl-C
	@python3 tools/logs/watch_logs.py $(HUB_IP) $(HUB_PORT)

viewer: ## Open Black Box at http://127.0.0.1:8008 to browse and summarize logs
	python3 tools/blackbox/log_viewer.py

export: ## Matches as one HTML file to send (`make export MATCH="Playoff 3"`; without MATCH, the newest day's)
	@python3 tools/blackbox/export_matches.py $(if $(MATCH),--match "$(MATCH)") $(if $(DAY),--day $(DAY))

.PHONY: help build test deploy install hot connect scrcpy limelight pull-logs watch viewer export
