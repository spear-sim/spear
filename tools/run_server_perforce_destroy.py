#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

#
# Destroys a Perforce server that was created with run_server_perforce_create.py, along with the resources that
# run_server_perforce_update.py created for it. This is the opposite of run_server_perforce_create.py, and it finds each
# resource by the same name that run_server_perforce_create.py gives it. Every setting except the args is hard-coded
# below.
#
# We run the following steps:
#
#     1.  Find the instances named <aws-instance-name>, <aws-instance-name>-new, <aws-instance-name>-old, and
#         <aws-instance-name>-terminated (see spear.server.get_aws_new_instance_name(...)), and check that every volume
#         attached to them is either unnamed or named <aws-instance-name>-volume-*, so we don't destroy an instance that
#         run_server_perforce_create.py didn't create. If the instance named <aws-instance-name> exists, we check via SSH
#         that its ~/.spconfig declares SERVER_TYPE "perforce" (see spear.server.get_aws_resources_to_destroy(...)).
#     2.  Find the backup plan, the data volumes, the snapshots taken by run_server_perforce_update.py, the elastic IP,
#         and the security group (if run_server_perforce_create.py created it). Log everything that will be destroyed,
#         and ask the user to type the full name of the instance to confirm.
#     3.  Delete the backup selection and the backup plan, so AWS Backup doesn't start a backup while we are destroying
#         the instance. Terminate the instances, which deletes the volumes that they were launched with from the AMI.
#     4.  Delete the data volumes, the snapshots, the elastic IP, and the security group (see
#         spear.server.destroy_aws_resources(...)).
#
# We don't delete the recovery points in the AWS Backup vault, which expire on their own (see backup_rules in
# run_server_perforce_create.py), or the vault and the IAM role, which are shared. We don't remove the Perforce server's
# entries from ~/.p4trust and ~/.p4tickets on this machine.
#
# It is safe to fix the problem and run this script again with the same arguments if it fails or is interrupted, and it
# continues where it left off.
#
# Requires the system ssh client. See run_server_default_pre_update.py for how AWS credentials are read.
#
# Example:
#
#     python run_server_perforce_destroy.py \
#         --aws-instance-name my-aws-instance \
#         --aws-region my-region-1 \
#         --ssh-key ~/.ssh/aws/my-aws-key-pair.pem
#

import argparse
import spear


parser = argparse.ArgumentParser()
parser.add_argument("--aws-instance-name", required=True) # value of the instance's Name tag
parser.add_argument("--aws-region", required=True)
parser.add_argument("--ssh-key", required=True)
parser.add_argument("--aws-profile")
parser.add_argument("--ssh-port", type=int, default=22)
parser.add_argument("--ssh-user", default="ubuntu")
args = parser.parse_args()

server_type = "perforce"


if __name__ == "__main__":

    # local
    spear.server.check_local_ssh(args=args)

    # aws
    aws_session = spear.server.create_aws_session(aws_region=args.aws_region, aws_profile=args.aws_profile)
    spear.server.check_aws_caller_identity(aws_session=aws_session)
    resources = spear.server.get_aws_resources_to_destroy(args=args, aws_session=aws_session, server_type=server_type)

    if resources is not None:

        # local
        spear.server.check_local_destroy_confirmation(args=args)

        # aws
        spear.server.destroy_aws_resources(args=args, aws_session=aws_session, resources=resources)

    spear.log("Done.")
