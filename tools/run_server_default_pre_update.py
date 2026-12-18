#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

#
# Steps to run before moving an EC2 instance's persistent EBS volumes to a new instance launched from a newer AMI. This
# script only handles instances whose ~/.spconfig declares SERVER_TYPE "default" (see
# spear.server.get_remote_spconfig(...)). For other server types, run run_server_<server-type>_pre_update.py
# instead (e.g., run_server_perforce_pre_update.py), which runs these steps too.
#
# Every step is read-only: we only call AWS "describe" APIs and open read-only SSH sessions. We stop at the first failed
# step, because later steps assume earlier ones succeeded. Among other things, we check that no update of the instance
# is already in progress, and that the new AMI (--aws-ami-id) is compatible with the instance. If every step succeeds,
# we save this script's args (except --local-output-dir) to args.json, a new update ID and the AWS
# descriptions of the instance, its elastic IP (if it has one), and its volumes to aws_instance.json, the instance's
# block devices and /etc/fstab to lsblk.json and fstab, the SSH user's ~/.spconfig (which is required) to spconfig, and
# /etc/iptables/rules.v4 and rules.v6 (if they exist) to the iptables dir, in --local-output-dir/<aws-instance-name>.
# run_server_default_update.py reads these files to perform the update, so it only needs --aws-instance-name (and
# --local-output-dir, if you specified it for this script).
#
# Since this script is read-only, you can run it as many times as you want before an update. Each run deletes and
# replaces the saved files, including the update ID, and run_server_default_update.py only performs one update per
# update ID, so run this script again before each update.
#
# Requires the system ssh client. AWS credentials come from --aws-profile if it is specified, otherwise from the
# AWS_ACCESS_KEY_ID, AWS_SECRET_ACCESS_KEY, and AWS_SESSION_TOKEN environment variables. To use credentials from the
# KLAM login page, paste them into ~/.aws/credentials under a [profile-name] line and specify --aws-profile, or set
# the environment variables.
#
# Example:
#
#     python run_server_default_pre_update.py
#         --aws-ami-id ami-00123456789abcdef
#         --aws-instance-name my-aws-instance \
#         --aws-region my-region-1 \
#         --ssh-key ~/.ssh/aws/my-aws-key-pair.pem
#

import argparse
import os
import spear


parser = argparse.ArgumentParser()
parser.add_argument("--aws-ami-id", required=True)        # AMI for the new instance
parser.add_argument("--aws-instance-name", required=True) # value of the instance's Name tag
parser.add_argument("--aws-region", required=True)
parser.add_argument("--ssh-key", required=True)
parser.add_argument("--aws-profile")
parser.add_argument("--local-output-dir", default=spear.path.realpath(os.path.dirname(__file__), "tmp", "run_server"))
parser.add_argument("--ssh-port", type=int, default=22)
parser.add_argument("--ssh-user", default="ubuntu")
args = parser.parse_args()

server_type = "default"


if __name__ == "__main__":

    # aws
    aws_session = spear.server.create_aws_session(aws_region=args.aws_region, aws_profile=args.aws_profile)
    aws_instance_desc = spear.server.check_aws_instance(args=args, aws_session=aws_session, server_type=server_type)

    # local
    spear.server.write_local_output_files(args=args, aws_instance_desc=aws_instance_desc, server_type=server_type)

    spear.log(
        f"The instance {aws_instance_desc['aws_instance']['InstanceId']} named '{args.aws_instance_name}' passed all checks, ",
        f"and the files for this update were saved to {spear.server.get_local_output_dir(args=args)}. Nothing has been changed yet. ",
        "To perform the update, run run_server_default_update.py with the same --aws-instance-name and --local-output-dir.")
    spear.log("Done.")
