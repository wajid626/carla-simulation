#!/usr/bin/env bash
set -euo pipefail

REGION="${AWS_REGION:-us-east-2}"
INSTANCE_TYPE="${INSTANCE_TYPE:-g4dn.xlarge}"
AMI_ID="${AMI_ID:-ami-092afa48081af12aa}"
MARKET_TYPE="${MARKET_TYPE:-spot}"
KEY_NAME="${KEY_NAME:-carla-aws-key}"
KEY_FILE="${KEY_FILE:-$PWD/carla-aws-key.pem}"
ALLOWED_CIDR="${ALLOWED_CIDR:-70.188.197.212/32}"
VPC_CIDR="${VPC_CIDR:-10.77.0.0/16}"
SUBNET_CIDR="${SUBNET_CIDR:-10.77.1.0/24}"
AZ="${AZ:-}"
NAME_PREFIX="${NAME_PREFIX:-carla}"

echo "Using region: $REGION"
echo "Using AMI: $AMI_ID"
echo "Using instance type: $INSTANCE_TYPE"
echo "Using market type: $MARKET_TYPE"
echo "Restricting inbound access to: $ALLOWED_CIDR"

if [[ -z "$AZ" ]]; then
  AZ="$(aws ec2 describe-instance-type-offerings \
    --region "$REGION" \
    --location-type availability-zone \
    --filters "Name=instance-type,Values=${INSTANCE_TYPE}" \
    --query 'InstanceTypeOfferings[0].Location' \
    --output text)"
fi
echo "Using availability zone: $AZ"

if ! aws ec2 describe-key-pairs --region "$REGION" --key-names "$KEY_NAME" >/dev/null 2>&1; then
  echo "Creating EC2 key pair: $KEY_NAME"
  aws ec2 create-key-pair \
    --region "$REGION" \
    --key-name "$KEY_NAME" \
    --query 'KeyMaterial' \
    --output text > "$KEY_FILE"
  chmod 600 "$KEY_FILE"
else
  echo "Using existing EC2 key pair: $KEY_NAME"
  if [[ ! -f "$KEY_FILE" ]]; then
    echo "Warning: $KEY_FILE does not exist locally. SSH will require the matching private key."
  fi
fi

VPC_ID="$(aws ec2 describe-vpcs \
  --region "$REGION" \
  --filters "Name=tag:Name,Values=${NAME_PREFIX}-vpc" \
  --query 'Vpcs[0].VpcId' \
  --output text)"

if [[ "$VPC_ID" == "None" ]]; then
  echo "Creating VPC"
  VPC_ID="$(aws ec2 create-vpc \
    --region "$REGION" \
    --cidr-block "$VPC_CIDR" \
    --tag-specifications "ResourceType=vpc,Tags=[{Key=Name,Value=${NAME_PREFIX}-vpc}]" \
    --query 'Vpc.VpcId' \
    --output text)"
  aws ec2 modify-vpc-attribute --region "$REGION" --vpc-id "$VPC_ID" --enable-dns-support '{"Value":true}'
  aws ec2 modify-vpc-attribute --region "$REGION" --vpc-id "$VPC_ID" --enable-dns-hostnames '{"Value":true}'
fi

SUBNET_ID="$(aws ec2 describe-subnets \
  --region "$REGION" \
  --filters "Name=tag:Name,Values=${NAME_PREFIX}-public-subnet-${AZ}" "Name=vpc-id,Values=${VPC_ID}" "Name=availability-zone,Values=${AZ}" \
  --query 'Subnets[0].SubnetId' \
  --output text)"

if [[ "$SUBNET_ID" == "None" ]]; then
  echo "Creating public subnet"
  SUBNET_ID="$(aws ec2 create-subnet \
    --region "$REGION" \
    --vpc-id "$VPC_ID" \
    --cidr-block "$SUBNET_CIDR" \
    --availability-zone "$AZ" \
    --tag-specifications "ResourceType=subnet,Tags=[{Key=Name,Value=${NAME_PREFIX}-public-subnet-${AZ}}]" \
    --query 'Subnet.SubnetId' \
    --output text)"
  aws ec2 modify-subnet-attribute --region "$REGION" --subnet-id "$SUBNET_ID" --map-public-ip-on-launch
fi

IGW_ID="$(aws ec2 describe-internet-gateways \
  --region "$REGION" \
  --filters "Name=tag:Name,Values=${NAME_PREFIX}-igw" \
  --query 'InternetGateways[0].InternetGatewayId' \
  --output text)"

if [[ "$IGW_ID" == "None" ]]; then
  echo "Creating internet gateway"
  IGW_ID="$(aws ec2 create-internet-gateway \
    --region "$REGION" \
    --tag-specifications "ResourceType=internet-gateway,Tags=[{Key=Name,Value=${NAME_PREFIX}-igw}]" \
    --query 'InternetGateway.InternetGatewayId' \
    --output text)"
fi

ATTACHED_VPC="$(aws ec2 describe-internet-gateways \
  --region "$REGION" \
  --internet-gateway-ids "$IGW_ID" \
  --query 'InternetGateways[0].Attachments[0].VpcId' \
  --output text)"
if [[ "$ATTACHED_VPC" == "None" ]]; then
  aws ec2 attach-internet-gateway --region "$REGION" --internet-gateway-id "$IGW_ID" --vpc-id "$VPC_ID"
fi

RTB_ID="$(aws ec2 describe-route-tables \
  --region "$REGION" \
  --filters "Name=tag:Name,Values=${NAME_PREFIX}-public-rtb" "Name=vpc-id,Values=${VPC_ID}" \
  --query 'RouteTables[0].RouteTableId' \
  --output text)"

if [[ "$RTB_ID" == "None" ]]; then
  echo "Creating route table"
  RTB_ID="$(aws ec2 create-route-table \
    --region "$REGION" \
    --vpc-id "$VPC_ID" \
    --tag-specifications "ResourceType=route-table,Tags=[{Key=Name,Value=${NAME_PREFIX}-public-rtb}]" \
    --query 'RouteTable.RouteTableId' \
    --output text)"
  aws ec2 create-route --region "$REGION" --route-table-id "$RTB_ID" --destination-cidr-block 0.0.0.0/0 --gateway-id "$IGW_ID" >/dev/null || true
fi

ASSOC="$(aws ec2 describe-route-tables \
  --region "$REGION" \
  --route-table-ids "$RTB_ID" \
  --query "RouteTables[0].Associations[?SubnetId=='${SUBNET_ID}'].RouteTableAssociationId | [0]" \
  --output text)"
if [[ "$ASSOC" == "None" ]]; then
  aws ec2 associate-route-table --region "$REGION" --route-table-id "$RTB_ID" --subnet-id "$SUBNET_ID" >/dev/null
fi

SG_ID="$(aws ec2 describe-security-groups \
  --region "$REGION" \
  --filters "Name=group-name,Values=${NAME_PREFIX}-sg" "Name=vpc-id,Values=${VPC_ID}" \
  --query 'SecurityGroups[0].GroupId' \
  --output text)"

if [[ "$SG_ID" == "None" ]]; then
  echo "Creating security group"
  SG_ID="$(aws ec2 create-security-group \
    --region "$REGION" \
    --group-name "${NAME_PREFIX}-sg" \
    --description "CARLA simulator access" \
    --vpc-id "$VPC_ID" \
    --tag-specifications "ResourceType=security-group,Tags=[{Key=Name,Value=${NAME_PREFIX}-sg}]" \
    --query 'GroupId' \
    --output text)"
fi

aws ec2 authorize-security-group-ingress --region "$REGION" --group-id "$SG_ID" --ip-permissions \
  "IpProtocol=tcp,FromPort=22,ToPort=22,IpRanges=[{CidrIp=${ALLOWED_CIDR},Description=SSH from local IP}]" >/dev/null 2>&1 || true
aws ec2 authorize-security-group-ingress --region "$REGION" --group-id "$SG_ID" --ip-permissions \
  "IpProtocol=tcp,FromPort=2000,ToPort=2002,IpRanges=[{CidrIp=${ALLOWED_CIDR},Description=CARLA RPC from local IP}]" >/dev/null 2>&1 || true

EXISTING_INSTANCE="$(aws ec2 describe-instances \
  --region "$REGION" \
  --filters "Name=tag:Name,Values=${NAME_PREFIX}-server" "Name=instance-state-name,Values=pending,running,stopping,stopped" \
  --query 'Reservations[0].Instances[0].InstanceId' \
  --output text)"

if [[ "$EXISTING_INSTANCE" != "None" ]]; then
  INSTANCE_ID="$EXISTING_INSTANCE"
  STATE="$(aws ec2 describe-instances --region "$REGION" --instance-ids "$INSTANCE_ID" --query 'Reservations[0].Instances[0].State.Name' --output text)"
  if [[ "$STATE" == "stopped" ]]; then
    echo "Starting existing instance: $INSTANCE_ID"
    aws ec2 start-instances --region "$REGION" --instance-ids "$INSTANCE_ID" >/dev/null
  else
    echo "Using existing instance: $INSTANCE_ID ($STATE)"
  fi
else
  echo "Launching CARLA EC2 instance"
  MARKET_OPTIONS=()
  if [[ "$MARKET_TYPE" == "spot" ]]; then
    MARKET_OPTIONS=(
      --instance-market-options
      "MarketType=spot,SpotOptions={SpotInstanceType=persistent,InstanceInterruptionBehavior=stop}"
    )
  fi
  INSTANCE_ID="$(aws ec2 run-instances \
    --region "$REGION" \
    --image-id "$AMI_ID" \
    --instance-type "$INSTANCE_TYPE" \
    "${MARKET_OPTIONS[@]}" \
    --key-name "$KEY_NAME" \
    --subnet-id "$SUBNET_ID" \
    --security-group-ids "$SG_ID" \
    --block-device-mappings "DeviceName=/dev/sda1,Ebs={VolumeSize=200,VolumeType=gp3,DeleteOnTermination=true}" \
    --user-data "file://$PWD/aws-carla-user-data.sh" \
    --tag-specifications "ResourceType=instance,Tags=[{Key=Name,Value=${NAME_PREFIX}-server}]" "ResourceType=volume,Tags=[{Key=Name,Value=${NAME_PREFIX}-volume}]" \
    --query 'Instances[0].InstanceId' \
    --output text)"
fi

echo "Waiting for instance to run: $INSTANCE_ID"
aws ec2 wait instance-running --region "$REGION" --instance-ids "$INSTANCE_ID"

PUBLIC_DNS="$(aws ec2 describe-instances --region "$REGION" --instance-ids "$INSTANCE_ID" --query 'Reservations[0].Instances[0].PublicDnsName' --output text)"
PUBLIC_IP="$(aws ec2 describe-instances --region "$REGION" --instance-ids "$INSTANCE_ID" --query 'Reservations[0].Instances[0].PublicIpAddress' --output text)"

cat <<EOF

CARLA AWS instance is running.

Instance ID: $INSTANCE_ID
Public IP:   $PUBLIC_IP
Public DNS:  $PUBLIC_DNS

SSH:
  ssh -i "$KEY_FILE" ubuntu@$PUBLIC_DNS

Check install progress:
  ssh -i "$KEY_FILE" ubuntu@$PUBLIC_DNS 'cloud-init status --wait && /home/ubuntu/check-carla.sh'

CARLA client endpoint:
  $PUBLIC_IP:2000

Stop when idle:
  aws ec2 stop-instances --region "$REGION" --instance-ids "$INSTANCE_ID"
EOF
