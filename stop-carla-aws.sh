#!/usr/bin/env bash
set -euo pipefail

AWS_REGION="${AWS_REGION:-us-east-1}"
INSTANCE_ID="${INSTANCE_ID:-i-0ff4409dc28734d3c}"

aws ec2 stop-instances --region "$AWS_REGION" --instance-ids "$INSTANCE_ID"
echo "Stop requested for $INSTANCE_ID in $AWS_REGION"
